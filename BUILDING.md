# Building, flashing and testing

This covers the Pico firmware, the host-side tests, the Raspberry Pi optical-flow program, and regenerating the geoid table. For what the unit does, see [README.md](README.md). For the design, see [plans/README.md](plans/README.md).

## Requirements

- **Pico SDK 2.3.1**, with `PICO_SDK_PATH` pointing at it. Clone it with its submodules (`git submodule update --init` inside the SDK); the CYW43439 driver, BTstack and lwIP come from there.
- **Arm GCC** (`arm-none-eabi-gcc`), tested with 14.2.
- **CMake** 3.13 or newer and **Ninja**.
- **picotool** 2.3.1 (the SDK builds it itself if it can't find one, which is slow).
- **Python 3** for `check_ram_path.py` and the tools in `firmware/tools/`. `field_log.py` and the TM210 tools use `pyserial`; `ubx_valget_decode.py` calls `pdftotext` (poppler, in Git for Windows' `/mingw64/bin`).
- A host C compiler (`gcc`) for the host tests.

On Linux (Debian 13 and similar):

```bash
sudo apt install cmake ninja-build gcc-arm-none-eabi libnewlib-arm-none-eabi build-essential python3 python3-serial
```

On Windows, Raspberry Pi's Pico SDK installer or the VS Code Pico extension gives the toolchain, CMake, Ninja and picotool. If the build can't find them, open a new shell: an old one may still have the `Path` and `PICO_SDK_PATH` from before the install.

WSL 2 on Windows works as a Linux host: install the packages above in its Ubuntu, clone the Pico SDK 2.3.1 (with its submodules) and picotool 2.3.1 inside WSL, build picotool there and set `PICO_SDK_PATH` and `picotool_DIR` in `~/.profile`. Without `libusb-1.0-0-dev` picotool builds without USB support, which the firmware build doesn't need. Build from the Windows checkout (`/mnt/c/...`) into a folder in the WSL file system (`cmake -S firmware -B ~/build/<name> -G Ninja`); WSL 2 reaches Windows files through a file share, so a build folder under `/mnt/c` is slower.

## Get the code

```bash
git clone https://github.com/rjl11/OpenGINS.git
cd OpenGINS
git submodule update --init --recursive
```

The submodules are INSLIB (the filter, compiled in), Bosch's BMP5 API (compiled in), and three reference repositories that are not compiled (Adafruit's BMP5xx library, WIZnet's ioLibrary for the W5500 and INNO-MAKER's OV9281 camera repository).

## Build the Pico firmware

```bash
cmake -S firmware -B firmware/build -G Ninja
ninja -C firmware/build
```

This is the one build for now: the pair of `plans/coprocessor-split.md`, a plain Pico 2 as the main unit and a Pico 2 W as its network coprocessor. The outputs are `firmware/build/app.uf2` (the main unit; copy to its BOOTSEL drive), `firmware/build/coproc.uf2` (the coprocessor, built for the `pico2_w` in `firmware/build/coproc` from the same tree), their `.elf` files (for SWD), `app.dis` (disassembly, for the check below) and `partition_table.uf2`, the same for both boards (below, "Flash"). The one-board builds (`-DAPP_ROLE=all`, with `PICO_BOARD=pico2_w` or `pico2`) are still in the tree but out of scope for now: not built, checked or documented further here.

### Build options

Pass them on the `cmake -S` line with `-D<option>=<value>`. Change one by running cmake again with the new value; the build directory keeps the last one.

| Option | Values (default first) | Meaning |
|---|---|---|
| `PICO_BOARD` | `pico2` (default), `pico2_w` | The main unit is a plain Pico 2. `pico2_w` is the coprocessor's sub-build (`firmware/build/coproc`, made by the main build); a `pico2_w` main unit is a one-board build, out of scope for now |
| `ETH_STACK` | `sockets` on `pico2_w`, `lwip` on `pico2` | How the W5500 is driven: its own UDP sockets, or socket 0 in MACRAW as an lwIP interface (`app/eth_netif.c`). `lwip` carries the same UDP channels (`$PAOGI`, RTCM, front unit, AgIO) and also ARP, ping and, on a `pico2`, the web pages. On a `pico2_w` it needs `WEB_MODE=off` |
| `GNSS_ANTENNA_MODE` | `single`, `dual` | One antenna, or two for a UM982 with GNSS heading. The web page can override it (applied at reboot) |
| `APP_ROLE` | `main` (default), `all` | `main`: the Pico 2 main unit of `plans/coprocessor-split.md`, with the network coprocessor on GP16-21 (the W5500's pins). The coprocessor serves the pages and runs Wi-Fi, Bluetooth LE, NTRIP, the UDP broadcasts, the front unit's UDP, the network console, NTP and the network update of both boards; the main unit has no lwIP, CYW43, BTstack, httpd or W5500 code (`app/web/web_link.c`, `app/svc_link.c`, `app/console_link.c`, `app/ota_link.c`, `app/eth_link.c`). Needs `WEB_MODE=always`, `ETH_STACK=sockets` (the defaults). The build also makes `coproc.uf2`. `all`: one board does everything, out of scope for now |
| `PLATFORM` | `pole`, `tractor`, `multirotor`, `fixed_wing` | When the GNSS course counts as a heading for the magnetometer calibration. The antenna height (`APP_ANT_HEIGHT_M`, 2 m, set on the web page) is used on `pole` and `tractor` and ignored on the UAV platforms. The web page can override it (applied at reboot) |
| `WEB_MODE` | `always`, `switch`, `off` | Wi-Fi and the web page always on; only when GPIO22 is pulled to GND at boot; or built without Wi-Fi |
| `BLUETOOTH` | `on` on `pico2_w`, `off` on `pico2` | Bluetooth LE to SW Maps (the Nordic UART Service: `$GNGGA` / `$GNRMC` / `$GNGST` out at 10 Hz and the receiver's GSA / GSV at 1 Hz, RTCM in; `app/bt/bt_nus.c`, `plans/rtcm-over-bluetooth.md`). Built in, it starts at boot only when the survey pole is the platform, with or without Wi-Fi. Refused on `pico2` (no radio) |
| `WIFI_MODE` | `auto`, `sta`, `ap` | Join a network and fall back to the open access point `OpenGINS` (192.168.4.1) if it hasn't joined within 30 s; station only; or the access point from boot |
| `WIFI_STA_SSID` | see `firmware/CMakeLists.txt` | Network to join |
| `WIFI_STA_PASSWORD` | empty (open network) | Password for that network |
| `OTA` | `on` (with the web server), `off` | Firmware update over the network (`plans/ota-update.md`): the image is flagged try-before-you-buy and hashed, runs from an A/B partition and takes a new UF2 on `POST /update`; the build also writes `partition_table.uf2`. Such an image starts only from the BOOTSEL drive, `picotool load -x` or the update itself, not after an SWD write: use `OTA=off` for SWD. `WEB_MODE=off` builds `OTA=off` |
| `APP_CORE0_OPT` | `-O2` (also `-O3`, `-Os`) | Optimisation of core 0's own sources; the core 1 path stays at `-O3`. On the bench core 0 ran at about 15.5 % load at `-O2`, 20 % at `-O3` and 38 % at `-Os` (reasons in `firmware/CMakeLists.txt`) |

Example, a tractor build for a UM982 with two antennas, joining your own network:

```bash
cmake -S firmware -B firmware/build -G Ninja -DPLATFORM=tractor -DGNSS_ANTENNA_MODE=dual -DWIFI_STA_SSID=MyNetwork -DWIFI_STA_PASSWORD=secret
```

### Check that the filter runs from SRAM

The filter on core 1 and the timestamping interrupt handlers must not run from flash: flash access stalls while the Wi-Fi driver or a settings write uses it, and that would break the 800 Hz timing. The linker override in `firmware/link/` places them in SRAM. After every build, run from the repo root:

```bash
python firmware/tools/check_ram_path.py firmware/build/app.dis
```

It must report nothing in flash that is reachable from core 1 or the ISRs. If code on core 1 starts calling a new SDK or libc function, add the file that holds it to `firmware/link/default_text_excludes.incl`.

### Continuous integration

`.github/workflows/build.yml` runs on every push to `main`, on pull requests and by hand. It builds the firmware in a Debian 13 container (`arm-none-eabi-gcc` 14.2, Pico SDK 2.3.1) in one configuration, the pair (defaults), and runs `check_ram_path.py` on the main unit. It also runs the host tests below. `app.uf2`, `coproc.uf2`, their `.elf` files and `partition_table.uf2` can be downloaded from the run's artifacts.

`.github/workflows/release.yml` makes a release from a version tag: push a tag such as `v0.1.0` (`git tag v0.1.0 && git push origin v0.1.0`). It runs the same build and tests, then publishes a GitHub release with the pair: `opengins-<tag>-main.uf2` (Pico 2), `opengins-<tag>-coproc.uf2` (Pico 2 W) and `opengins-<tag>-partition-table.uf2`. Only the two newest releases are kept. Older releases are deleted, but their tags stay.

### Build hosts with little RAM

On a board with under 1 GB of RAM (a Raspberry Pi Zero 2 W, for example), build with one job and add a swap file of about 2 GB. The SDK builds `pioasm` and `picotool` as nested CMake projects that ignore Ninja's `-j1` but follow `CMAKE_BUILD_PARALLEL_LEVEL`:

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
cmake -S firmware -B firmware/build -G Ninja
ninja -j1 -C firmware/build
```

## Flash

**Coprocessor on a wired pair: disconnect the wire from main GP20 to the coprocessor's `RUN` before flashing it over BOOTSEL or SWD**, and connect it again afterwards. In BOOTSEL, or halted by a debugger, the coprocessor sends nothing on the link. After 5 s of silence the main unit resets it, and again every 10 s, which can interrupt the write. Holding the main unit in BOOTSEL instead is not a safe substitute: GP20's default pull-down then works against the weak pull-up on `RUN`. Updates over the network don't need this.

### UF2 over USB

Hold BOOTSEL while plugging in the Pico 2 W, then copy `firmware/build/app.uf2` to the drive that appears. Or, with picotool:

```bash
picotool load -x firmware/build/app.uf2
```

`picotool load -f -x` is meant to reboot a running app into BOOTSEL first. On our bench it sometimes rebooted straight back into the app and the load failed; then use BOOTSEL or SWD.

### Partition table, once per unit

An `OTA=on` build runs from one of two partitions, A and B (`firmware/link/partition_table.json`, `plans/ota-update.md`). Install the table once over USB, then the firmware:

```bash
picotool load firmware/build/partition_table.uf2
picotool reboot -u
picotool load -x firmware/build/app.uf2
```

Or copy `partition_table.uf2` to the BOOTSEL drive, wait for the drive to come back (hold BOOTSEL and replug if it doesn't), and copy `app.uf2`. The settings, IMU calibration and pole mount stay: they are at the end of the flash, outside the table. Without the table an `OTA=on` image still runs, but `ota.why` in `/status.json` says the update is unavailable.

### Over the network

With the table installed and the unit on the station network (an update over the open access point is refused):

```bash
python firmware/tools/ota_upload.py opengins.local firmware/build/app.uf2
```

or the "Firmware update" card at the bottom of the config page. The UF2 goes into the partition not running; the unit reboots into it and keeps it once its main loop has run 4 s. If the new image faults or hangs before that, the previous one boots again. The tool prints the firmware and partition before and after. While the flash is written the filter output stalls for about 50 ms per 4 KB sector (estimate, not yet measured): don't update a unit in use.

### SWD with a Debug Probe

SWD writes the ELF at the start of the flash, over the partition table, and an `OTA=on` image doesn't start after an SWD write: build with `-DOTA=off` (in its own build folder) for SWD. To go back to the update, install the table again over USB.

With a Raspberry Pi Debug Probe (or another CMSIS-DAP probe) and Raspberry Pi's OpenOCD fork (the `rpi-common` branch; upstream OpenOCD 0.12.0 has no RP2350 target):

```bash
openocd -f interface/cmsis-dap.cfg -f target/rp2350.cfg -c "adapter speed 5000" -c init -c "reset halt" -c "mww 0x40022000 0x0C000004" -c "flash write_image erase firmware/build/app.elf" -c "verify_image firmware/build/app.elf" -c "reset run" -c exit
```

The `mww` line holds DMA, UART0 and UART1 in reset (bits 2, 26 and 27 of the RESETS set alias at `0x40022000`). Without it, the running app's UART DMA keeps writing into SRAM while OpenOCD uses it as a flash buffer, and whole 4 KB sectors come out wrong once the IMU is streaming. Speeds from 5 to 30 MHz verified on our wiring. The write takes about 9 s whatever the speed, because the flash chip's erase and program time sets the pace.

The Pico 2 W has no SWD connector. Solder a 3-pin header to its SWCLK, GND and SWDIO pads (labelled in [docs/pico2w-pinout.svg](docs/pico2w-pinout.svg)) and connect them to the probe's "D" port: SWCLK to SC (orange), GND to GND (black), SWDIO to SD (yellow).

### Debugging

```bash
openocd -f interface/cmsis-dap.cfg -f target/rp2350.cfg -c "adapter speed 5000" -c "bindto 0.0.0.0"
```

and in another shell (`gdb-multiarch` on Debian, `arm-none-eabi-gdb` elsewhere):

```bash
gdb-multiarch firmware/build/app.elf -ex "target extended-remote :3333"
```

## Run

The firmware prints a status report once a second on its USB serial port (USB CDC, so any terminal and any baud setting). UART0 is the IMU, so there is no stdio on a UART. With Wi-Fi on, the report includes the IP address; the web page is at that address or `opengins.local`. Commands typed on the USB port include `log on` for the field-test log, recorded and decoded with:

```bash
python firmware/tools/field_log.py --help
```

A long, unattended recording on a Linux host with the Pico on its USB (stop it with `sudo pkill -INT -f 'field_log.py record'`, which turns the log off on the Pico):

```bash
sudo nohup python3 firmware/tools/field_log.py record /dev/serial/by-id/usb-Raspberry_Pi_Pico_*-if00 -o log.bin -q --every 60 > log.txt 2>&1 < /dev/null &
```

The same stream is on the network console, TCP 9900 over Wi-Fi or the W5500 (web setting "Network console", on by default; `plans/network-serial-port.md`): `nc <address> 9900` or PuTTY (raw) for the text, and `field_log.py` takes a pyserial URL instead of a port. The log is one for USB and the console: `log off` from either (also field_log.py stopping) ends it for both.

```bash
python firmware/tools/field_log.py record socket://opengins.local:9900 -o log.bin
```

### Log tools

**SD card logs** (`plans/sd-card-logging.md`; web setting "SD log"): take the card out and give `field_log.py` the files of one log in order. They are read as one stream, the same records as the USB log plus the raw ones:

```bash
python firmware/tools/field_log.py summary /path/to/card/LOG*.BIN
python firmware/tools/field_log.py decode /path/to/card/LOG*.BIN -o temp/sdlog
```

`decode` also writes `raw_imu.bin` (the TM210 stream, for `tm210_to_imu_csv.py`; with the ISM330DHCX its FIFO words, for `ism330_to_imu_csv.py DIR`, which writes INSLIB's `imu.csv` for `allan_variance.py` with FREQ_FINE from `config.txt`), `raw_gnss.bin` (the receiver's COM1: Unicore binary or UBX, which RTKLIB reads for post-processing), `rtcm_in.rtcm` (the corrections the receiver got: the base for PPK), `config.txt` and `settings_vNN.bin`. Records after the last MARK of a file (a power cut) and reserved files never written are left out and counted. `field_log_1s.py` and `inslib_replay.c` read one file at a time and ignore the new record types.

For the barometer and height tuning (all in `firmware/tools/`; the Python ones need numpy and matplotlib):

- `field_log_1s.py LOG.bin OUT.csv`: barometer, GNSS height and fix, and INSLIB height as 1 s rows (a whole night in about 30 s; also works on a log still being written).
- `baro_night_plot.py LOG_1s.csv OUT.png`: the barometric height over the GNSS height by fix type, their difference while RTK fixed, pressure and temperature, satellites, INSLIB's `height_m`.
- `inslib_replay.c`: the logged IMU, magnetometer and barometer through INSLIB `nav_suite` with the firmware's settings (`app_config.h`) and simulated GNSS, RTK fixed for the whole run at the median of the logged fixed epochs, or with `--gnss logged` the receiver's own fixes as the firmware feeds them (options for the noise, the truth, the height source and the offset filter; run it without arguments for the list). It needs a host gcc; `inslib_replay.sh` builds it and runs both height sources in parallel, into `temp/replay/`. About 6 minutes for a 7 h log on a 6-core ARM board.
- `inslib_replay_plot.py OUT.png RUN.csv=label ...`: the published ellipsoid height against the truth, the local heights, the height a GNSS outage would hand over to, the offset filter.

```bash
python firmware/tools/field_log_1s.py log.bin temp/log_1s.csv
python firmware/tools/baro_night_plot.py temp/log_1s.csv temp/log_baro.png
sh firmware/tools/inslib_replay.sh log.bin
python firmware/tools/inslib_replay_plot.py temp/replay.png temp/replay/log_gnss.csv=gnss temp/replay/log_baro.csv=baro
```

### Bluetooth throughput

`ble_bench.py` measures the Bluetooth LE link (the Nordic UART Service, survey pole platform) from a Linux host with BlueZ and bleak (`sudo apt install bluez python3-bleak`), standing in for SW Maps: the MTU, the notification rate out (average and inside the GSA / GSV bursts), and writes in, with and without response and as long writes. With `--url` it reads the unit's own `bt` counters from `/status.json`, which is what counts for writes without response, since BlueZ queues those far faster than the link carries them. Each result is a JSON line; run `sudo btmon` alongside it for the connection interval and data length.

```bash
python3 firmware/tools/ble_bench.py --url http://<unit address> --secs 20
```

### Wi-Fi throughput

`firmware/tools/wifi_iperf/` is a separate Pico 2 W program, not part of the firmware: it joins the network and runs an iperf2 TCP server, nothing else, so the link is measured on its own. Build, options, the iperf commands and the results are in its `README.md`: on 2026-12-12 about 22 Mbit/s each way with an 8 × MSS window, 15–16 Mbit/s with the firmware's 4 × MSS (RSSI −61 dBm). With the firmware itself, parallel downloads of `config.html` give a rough figure (11 Mbit/s with four at once).

### Coprocessor link bench (Phases 0 and 1)

The main unit <-> network coprocessor link (`plans/coprocessor-split.md`) has two bench firmwares, built only by name: the main unit's end on a plain Pico 2 and the coprocessor's on a Pico 2 W, wired as `docs/wiring-coproc.svg` (main GP16-21 to the Pico 2 W's GP0-4 and `RUN`, the receiver's PPS to both).

```bash
cmake -S firmware -B firmware/build -G Ninja
ninja -C firmware/build link_bench           # link_bench.uf2 for the Pico 2
ninja -C firmware/build                      # coproc.uf2 for the Pico 2 W (with app.uf2)
```

Both print their end's counters on USB once a second; the main unit's block also shows the coprocessor's receive counts and its time fit (residuals, and the PPS check in ns). Console lines: on the main unit `r <B/s>` (main -> co rate), `d <B/s>` (the simulated COM1 drain that paces co -> main), `z` (zero both ends); on the coprocessor `r <B/s>` (its soak rate, sent once test data arrives from `link_bench`) and `w <B/s>` (UDP broadcasts on port 9999 as radio load, 0 by default). `rel ... bad` must stay 0.

Phase 1, the web page through the coprocessor: flash the main unit with `app.uf2` from the normal build, the Pico 2 W with `coproc.uf2`, same wiring.

The coprocessor joins Wi-Fi with the build's `WIFI_STA_SSID` until the main unit sends its network settings (saved in the Pico 2 W's flash, which then restarts once), falling back to the open AP as the one-board firmware does. The pages are the same; the main unit's USB status has a `LINK` line and `/status.json` a `wifi.link` object. Without the main unit for 3 s, `/status.json` says "main unit not responding" and a POST gets that error after 3 s.

Phase 2, same firmwares: the NTRIP client set on the web page runs on the coprocessor (its `NTRIP` line on the coprocessor's USB, the usual `NTRIP` line and `ntrip` in `/status.json` on the main unit); RTCM reaches COM1 through the main unit's `rtcm_src` (`RTCM` line). On the survey pole platform the coprocessor advertises Bluetooth LE for SW Maps. `$PAOGI` (port 9999) and the NMEA stream go as UDP broadcasts on the coprocessor's network. The coprocessor's `services` line counts RTCM messages, refusals (no credit) and NMEA out.

Ethernet on the coprocessor: a W5500 on the Pico 2 W's SPI1 (GP10 SCK, GP11 MOSI, GP12 MISO, GP13 CS, GP14 RSTn, GP15 INTn, `docs/wiring-coproc.svg`), switched on by "Ethernet fitted" on the web page with its addresses as before. `$PAOGI`, the NMEA stream, AgOpenWeb's RTCM on UDP 2233, the AgOpenGPS scan, the front unit, NTP, NTRIP and the console use it beside Wi-Fi. The coprocessor's `eth` line counts its traffic; the main unit's `ETH` line and `/status.json` `eth` show the coprocessor's W5500.

NTP on the coprocessor (`plans/ntp-server.md`, "Coprocessor"): wire the receiver's PPS to the coprocessor's GP5 as well as main GP6, then query the coprocessor's address (`ntpdate -q <coprocessor>` or `chronyc` as in the plan's bench results). The coprocessor's console line `ntp` shows its edges and the epochs paired; the main unit's `NTP` line and `/status.json` `ntp.co` the same.

Phase 4, network update of the pair (`plans/coprocessor-split.md`): install `partition_table.uf2` once over USB on both boards (as in "Partition table, once per unit"; the coprocessor uses the same file), then `coproc.uf2` and the main `app.uf2` once over BOOTSEL. After that, from the coprocessor's address:

```bash
curl --data-binary @firmware/build/app.uf2 http://<coprocessor>/update          # the main unit
curl --data-binary @firmware/build/coproc.uf2 http://<coprocessor>/update_co    # the coprocessor
```

(the web page's update form posts to `/update`, the main unit). Each board buys its new image only after the other answered on the link, so an image that can't reach it falls back within 17 s. When the link protocol changed, update either board first: until the other follows, the link carries only the update and the status page says so. `-DCOPROC_OTA=off` builds the coprocessor without its own update (an image for SWD).

Phase 3: `flow --udp auto` on the front unit finds the main unit through the coprocessor's beacon; the main unit's `FRONT` line shows the clock sync as on a one-board unit (its round trips are the radio's, the link's delay is taken out by the coprocessor's send stamps). The coprocessor's `front` line counts datagrams (`unstamped` while the sync-line fit is not valid) and the console's bytes. The network console is on the coprocessor's address, port as set on the web page.

## Host tests

Everything in `firmware/core/` is plain C that also builds on a PC, against the host side of the port layer in `firmware/tools/host/` (`port_impl.h`, `uart_dma.h`, a RAM-backed `flash_rec`). The tests cover the calibration, pole, ground-point, `$PAOGI`, GGA / RMC / GST, JSON writer, RTCM framing and source choice, the NTRIP client protocol, AgOpenGPS PGN, clock sync, GNSS time (UTC from the PPS), NTP server packets, front link, optical-flow speed, front IMU, flow-link, wheel speed and geoid code, the PPS edge counter, the coprocessor link (`test_link`: COBS, retransmits over a lossy wire, credits, restarts, documents in pieces, RTCM frames paced by a slow COM1 ring, the time fit), the main-loop load meter (`app/cpu_load.h`, with SysTick stood in by `firmware/tools/host/cpu_load/`), the Unicore binary and EasyProfile framers, the settings record, the GNSS / IMU glue, the IMU source switch, the best position, and the filter logic (`test_nav_filter`, built with INSLIB from `external/INSLIB`, so check out the submodules first). Each test exits with 0 when all checks pass. `firmware/tools/run_host_tests.sh` builds and runs all of them, from the repo root (`temp/` is git-ignored), stops at the first failure and exits with 0 when every test passed; CI runs the same script. It also checks that nothing under `firmware/core/` includes a Pico SDK, lwIP, TinyUSB or CYW43 header. The compile line of each test is in the script.

```bash
sh firmware/tools/run_host_tests.sh
```

Without a host gcc (on Windows, say), run it on a Linux host or in WSL; `CC` picks another compiler. In WSL (Ubuntu, with the packages above) it runs on the Windows checkout as it is (WSL starts in the current folder), from PowerShell in the repo root:

```powershell
wsl -d Ubuntu -- sh firmware/tools/run_host_tests.sh
```

The same frame is checked on the Pi side by `pi/flow/build/test_flow` and `python3 pi/flow/python/test_flow_link.py`. Change `common/flow_link.h` and both sides in one commit.

## Raspberry Pi optical-flow program

On the Pi (Raspberry Pi OS or Debian 13), with OpenCV and libcamera from the OS packages:

```bash
sudo apt install cmake ninja-build g++ libopencv-dev libcamera-dev
cmake -S pi/flow -B pi/flow/build -G Ninja
ninja -C pi/flow/build
pi/flow/build/test_flow
```

The Pi needs no submodules, so a plain `git clone` is enough there. See [pi/flow/README.md](pi/flow/README.md) for the camera and running it.

## u-blox configuration dumps

`firmware/tools/ubx_valget_decode.py` decodes a u-blox F9 configuration saved from u-center ("Receiver Configuration" `.txt`, a `MON-VER` line and `CFG-VALGET` replies in hex, the format of the AgOpenGPS F9P files) into key names and values. The key table comes from the interface description for the dump's firmware (its `MON-VER` line shows `FWVER`), in `docs/ublox/`. Several files print side by side; `--diff` keeps only the keys that differ, `--grep` filters by name, `--all` adds the keys the interface description doesn't list and the all-zero `CFG-MSGOUT` keys.

```bash
python firmware/tools/ubx_valget_decode.py --keys docs/ublox/u-blox-F9-HPG-1.13_InterfaceDescription_UBX-21023318.pdf "1.13 SingleAntennaRover.txt" --grep 'UART1|RATE'
```

`firmware/tools/ubx_cfg.py` talks to an F9P on a Linux serial port (its USB, or UART1 through an adapter with `--baud`), with no pyserial, so it runs on the small build hosts. It identifies the receiver (`info`), saves a layer in the same u-center format (`dump --layer ram|bbr|flash|default -o file`), writes the target configuration of [plans/gnss-ublox-f9p.md](plans/gnss-ublox-f9p.md) (`apply`, RAM + BBR + flash by default, `--dynmodel` for the platform), compares a layer with it (`check`), resets it (`reset`), and logs `NAV-PVT` / `NAV-HPPOSLLH` to a CSV with RTCM from a raw TCP stream (`log`). `--msm-fix` drops the NavIC MSMs and ends each epoch on the last MSM kept, which an F9P needs when the base ends its epochs with 1137 (see the plan, "Bench results"). Leave the 0.3 s pause before each BBR / flash read in place: back-to-back flash reads reset an HPG 1.13 receiver.

`firmware/tools/serial_bridge.py` joins two serial ports on a Linux host, for testing the firmware with an F9P that is on the host's USB: one end the F9P, the other the Debug Probe's UART wired to the Pico's UART1 (GP4 / GP5); the Pico then finds the receiver at 460800 as if it were on its UART1, without the time pulse.

```bash
python3 ubx_cfg.py /dev/ttyACM0 dump --layer flash -o f9p_flash.txt
python3 ubx_cfg.py /dev/ttyACM0 apply
python3 ubx_cfg.py /dev/ttyACM0 log -t 600 --rtcm <caster>:<port> --msm-fix --csv run.csv
```

`firmware/tools/f9p_rate_test.py` (next to `ubx_cfg.py`, which it imports) benchmarks rate and constellation settings: for each configuration in its list it sets the rate and systems in RAM, restarts GNSS, and logs for a fixed time with RTCM, one CSV per run; `f9p_rate_ana.py` turns the CSVs into a table (rate, gaps, time to float and fix, satellites, spread, the receiver's CPU load, latency). A hardware reset afterwards brings back the saved configuration. Method and results: [docs/gnss.md](docs/gnss.md#benchmarking).

```bash
python3 f9p_rate_test.py /dev/ttyACM0 <caster>:<port> 480 A_3sys_10Hz B_4sys_8Hz
python3 f9p_rate_ana.py A_3sys_10Hz.csv B_4sys_8Hz.csv
python3 ubx_cfg.py /dev/ttyACM0 reset
```

`firmware/tools/um98x_sky.py` does the same for a UM980 / UM982 on its USB-C (COM3): it logs `OBSVMB` (signals per system and band, carrier lock, C/N0) and `BESTNAVB` at the chosen rate with RTCM, prints a signal table, and with `--csv` writes the epochs in `f9p_rate_ana.py`'s format, so both receivers come out in one table. `--reset` reboots the receiver first and `--cmd` sends RAM settings after it; the run ends with a `RESET`, and COM3 is held at 115200 without `SAVECONFIG`.

```bash
python3 um98x_sky.py /dev/ttyUSB0 --rtcm <caster>:<port> -t 300 --rate 20 --reset     --cmd "MODE ROVER SURVEY" --cmd "CONFIG RTK MMPL 1" --csv um982_20Hz.csv
python3 f9p_rate_ana.py um982_20Hz.csv
```

## Geoid table for another area

`firmware/core/geoid_grid.c` is generated: Lantmäteriet's SWEN17_RH2000 grid (in `geoid/`, CC0) cut to a radius around the RTK base, because the whole grid doesn't fit in flash. To make it for your own base:

```bash
python firmware/tools/geoid_cut.py geoid/SWEN17_RH2000.txt --lat <base latitude> --lon <base longitude> --radius-km 100 -o firmware/core/geoid_grid.c
```

Then rebuild, and run `test_geoid` above to check the cut against the source grid. The model only covers Sweden; outside the cut the firmware uses the receiver's own geoid undulation. See [geoid/README.md](geoid/README.md).

## Rules for the code

- **Core 1 runs only the INSLIB filter**, in a plain loop that nothing preempts. Core 0 runs the UART DMA, the sensor parsers, the barometer, Wi-Fi and Bluetooth, written as separate modules with queues between them.
- **Timestamps are taken where the data arrives** (`time_us_64()` in the ISR or DMA-complete handler), not where it is processed.
- **The filter's hot path and the timestamping ISRs live in SRAM** (`__not_in_flash_func` or the linker override); check with `check_ram_path.py` after each build.
- **Every pin, bus instance and baud rate is in `firmware/app/board_pins.h`.** No other file names a GPIO number; drivers get their pins through their config structs.
- **GP16–21 (SPI0) are the W5500 Ethernet option**, driven only while "Ethernet fitted" is on in the web config (always on a plain Pico 2, `PICO_BOARD=pico2`). **ADC input 3 / GP29 must never be read**: the CYW43439 shares it.
- **Shared code** goes in `firmware/core/` (no Pico SDK, lwIP, TinyUSB or CYW43 header; time, interrupts, PPS and flash through `firmware/core/port/`); Pico-only code in `firmware/app/`.
- **Drivers** are Pico SDK static libraries in `firmware/drivers/<name>/`, each with its own `CMakeLists.txt`; `firmware/drivers/bmp581` is the pattern. The TM210, UM98x and ZED-F9P drivers are shared code in `firmware/core/drivers/`, compiled into the app directly. Vendor code is a git submodule in `external/`.
- **The UM980 / UM982 is configured by the firmware at boot.** Never lock one of its ports (`CONFIG RXTYPE` can brick the receiver). Its own firmware is updated with Unicore's UPrecise over the module's USB-C, never from the Pico.
