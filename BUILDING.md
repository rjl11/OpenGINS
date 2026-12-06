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

The outputs are `firmware/build/app.uf2` (copy to the BOOTSEL drive), `app.elf` (for SWD) and `app.dis` (disassembly, for the check below).

### Build options

Pass them on the `cmake -S` line with `-D<option>=<value>`. Change one by running cmake again with the new value; the build directory keeps the last one.

| Option | Values (default first) | Meaning |
|---|---|---|
| `PICO_BOARD` | `pico2_w`, `pico2` | The board: Pico 2 W, or a plain Pico 2 with no radio. On `pico2` the W5500 is required and always on, and the web pages are served over it (`WEB_MODE=always`, with `ETH_STACK=lwip`); `WEB_MODE=switch` is refused there, and `off` builds a unit that can't be configured (`plans/pico-variants-and-options.md`). Use a build folder per board, e.g. `-B firmware/build-pico2`: a folder keeps its cached options |
| `ETH_STACK` | `sockets` on `pico2_w`, `lwip` on `pico2` | How the W5500 is driven: its own UDP sockets, or socket 0 in MACRAW as an lwIP interface (`app/eth_netif.c`). `lwip` carries the same UDP channels (`$PAOGI`, RTCM, front unit, AgIO) and also ARP, ping and, on a `pico2`, the web pages. On a `pico2_w` it needs `WEB_MODE=off` |
| `GNSS_ANTENNA_MODE` | `single`, `dual` | One antenna, or two for a UM982 with GNSS heading. The web page can override it (applied at reboot) |
| `PLATFORM` | `pole`, `tractor`, `multirotor`, `fixed_wing` | When the GNSS course counts as a heading for the magnetometer calibration. The antenna height (`APP_ANT_HEIGHT_M`, 2 m, set on the web page) is used on `pole` and `tractor` and ignored on the UAV platforms. The web page can override it (applied at reboot) |
| `WEB_MODE` | `always`, `switch`, `off` | Wi-Fi and the web page always on; only when GPIO22 is pulled to GND at boot; or built without Wi-Fi |
| `BLUETOOTH` | `on` on `pico2_w`, `off` on `pico2` | Bluetooth LE to SW Maps (the Nordic UART Service: `$GNGGA` / `$GNRMC` / `$GNGST` out at 10 Hz and the receiver's GSA / GSV at 1 Hz, RTCM in; `app/bt/bt_nus.c`, `plans/rtcm-over-bluetooth.md`). Built in, it starts at boot only when the survey pole is the platform, with or without Wi-Fi. Refused on `pico2` (no radio) |
| `WIFI_MODE` | `auto`, `sta`, `ap` | Join a network and fall back to the open access point `OpenGINS` (192.168.4.1) if it hasn't joined within 30 s; station only; or the access point from boot |
| `WIFI_STA_SSID` | see `firmware/CMakeLists.txt` | Network to join |
| `WIFI_STA_PASSWORD` | empty (open network) | Password for that network |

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

`.github/workflows/build.yml` runs on every push to `main`, on pull requests and by hand. It builds the firmware in a Debian 13 container (`arm-none-eabi-gcc` 14.2, Pico SDK 2.3.1) in six configurations (`pole`; `tractor`; `tractor` with `dual`; `multirotor` with `WEB_MODE=switch`; `WEB_MODE=off`; `tractor` on `PICO_BOARD=pico2`) and runs `check_ram_path.py` on each. It also runs the host tests below. Each configuration's `app.uf2` and `app.elf` can be downloaded from the run's artifacts.

`.github/workflows/release.yml` makes a release from a version tag: push a tag such as `v0.1.0` (`git tag v0.1.0 && git push origin v0.1.0`). It runs the same build and tests, then publishes a GitHub release with a single file, `opengins-<tag>-AOG.uf2`. That is the `tractor` build for AgOpenGPS / AgOpenWeb, with a single antenna and the other options at their defaults. Only the two newest releases are kept. Older releases are deleted, but their tags stay.

### Build hosts with little RAM

On a board with under 1 GB of RAM (a Raspberry Pi Zero 2 W, for example), build with one job and add a swap file of about 2 GB. The SDK builds `pioasm` and `picotool` as nested CMake projects that ignore Ninja's `-j1` but follow `CMAKE_BUILD_PARALLEL_LEVEL`:

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
cmake -S firmware -B firmware/build -G Ninja
ninja -j1 -C firmware/build
```

## Flash

### UF2 over USB

Hold BOOTSEL while plugging in the Pico 2 W, then copy `firmware/build/app.uf2` to the drive that appears. Or, with picotool:

```bash
picotool load -x firmware/build/app.uf2
```

`picotool load -f -x` is meant to reboot a running app into BOOTSEL first. On our bench it sometimes rebooted straight back into the app and the load failed; then use BOOTSEL or SWD.

### SWD with a Debug Probe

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

### Log tools

For the barometer and height tuning (all in `firmware/tools/`; the Python ones need numpy and matplotlib):

- `field_log_1s.py LOG.bin OUT.csv`: barometer, GNSS height and fix, and INSLIB height as 1 s rows (a whole night in about 30 s; also works on a log still being written).
- `baro_night_plot.py LOG_1s.csv OUT.png`: the barometric height over the GNSS height by fix type, their difference while RTK fixed, pressure and temperature, satellites, INSLIB's `height_m`.
- `inslib_replay.c`: the logged IMU, magnetometer and barometer through INSLIB `nav_suite` with the firmware's settings (`app_config.h`) and simulated GNSS, RTK fixed for the whole run at the median of the logged fixed epochs (options for the noise, the truth, the height source and the offset filter; run it without arguments for the list). It needs a host gcc; `inslib_replay.sh` builds it and runs both height sources in parallel, into `temp/replay/`. About 6 minutes for a 7 h log on a 6-core ARM board.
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

## Host tests

The calibration, pole, ground-point, `$PAOGI`, GGA / RMC / GST, JSON writer, RTCM framing and source choice, AgOpenGPS PGN, clock sync, front link, optical-flow speed, front IMU, flow-link, wheel speed and geoid code is plain C that also builds on a PC. Each test exits with 0 when all checks pass. From the repo root (`temp/` is git-ignored):

```bash
mkdir -p temp
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_fit.c firmware/app/imu_calib_fit.c -lm -o temp/test_imu_calib_fit && temp/test_imu_calib_fit
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_acc.c firmware/app/imu_calib_acc.c firmware/app/imu_calib_lsq.c -lm -o temp/test_imu_calib_acc && temp/test_imu_calib_acc
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_mag.c firmware/app/imu_calib_mag.c firmware/app/imu_calib_lsq.c -lm -o temp/test_imu_calib_mag && temp/test_imu_calib_mag
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_magchk.c firmware/app/imu_calib_magchk.c -lm -o temp/test_imu_calib_magchk && temp/test_imu_calib_magchk
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_imu_calib_rot.c firmware/app/imu_calib_rot.c firmware/app/imu_calib_lsq.c -lm -o temp/test_imu_calib_rot && temp/test_imu_calib_rot
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_pole_aid.c firmware/app/pole_aid.c -lm -o temp/test_pole_aid && temp/test_pole_aid
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_pole_mount.c firmware/app/pole_aid.c firmware/app/pole_mount_fit.c firmware/app/imu_calib_lsq.c -lm -o temp/test_pole_mount && temp/test_pole_mount
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_ground_point.c firmware/app/ground_point.c -lm -o temp/test_ground_point && temp/test_ground_point
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_lidar_range.c firmware/app/lidar_range.c -lm -o temp/test_lidar_range && temp/test_lidar_range
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_paogi.c firmware/app/paogi.c -lm -o temp/test_paogi && temp/test_paogi
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_nmea_out.c firmware/app/nmea_out.c firmware/app/paogi.c -lm -o temp/test_nmea_out && temp/test_nmea_out
gcc -O2 -Wall -Wextra -I firmware/app/web firmware/tools/test_jsonw.c firmware/app/web/jsonw.c -lm -o temp/test_jsonw && temp/test_jsonw
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_rtcm_frame.c firmware/app/rtcm_frame.c -o temp/test_rtcm_frame && temp/test_rtcm_frame
gcc -O2 -Wall -Wextra -I firmware/drivers/ublox_f9p firmware/tools/test_ubx.c firmware/drivers/ublox_f9p/ubx.c -lm -o temp/test_ubx && temp/test_ubx
gcc -O2 -Wall -Wextra -I firmware/app -I firmware/drivers/ublox_f9p firmware/tools/test_rtcm_msm.c firmware/drivers/ublox_f9p/rtcm_msm.c firmware/app/rtcm_frame.c -o temp/test_rtcm_msm && temp/test_rtcm_msm
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_aog_pgn.c firmware/app/aog_pgn.c firmware/app/rtcm_src.c -o temp/test_aog_pgn && temp/test_aog_pgn
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_clock_sync.c firmware/app/clock_sync.c -lm -o temp/test_clock_sync && temp/test_clock_sync
gcc -O2 -Wall -Wextra -I firmware/app -I common firmware/tools/test_front_link.c firmware/app/front_link.c firmware/app/clock_sync.c -lm -o temp/test_front_link && temp/test_front_link
gcc -O2 -Wall -Wextra -I firmware/app -I firmware/drivers/flow_io -I common firmware/app/flow_nav.c firmware/tools/test_flow_nav.c -lm -o temp/test_flow_nav && temp/test_flow_nav
gcc -O2 -Wall -Wextra -I firmware/app -I firmware/drivers/flow_io -I common firmware/app/front_imu.c firmware/tools/test_front_imu.c -lm -o temp/test_front_imu && temp/test_front_imu
gcc -O2 -Wall -Wextra -I common firmware/tools/test_flow_link.c -o temp/test_flow_link && temp/test_flow_link
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_speed_ppm.c firmware/app/speed_ppm.c -lm -o temp/test_speed_ppm && temp/test_speed_ppm
gcc -O2 -Wall -Wextra -I firmware/app firmware/tools/test_geoid.c firmware/app/geoid.c firmware/app/geoid_grid.c -lm -o temp/test_geoid && temp/test_geoid geoid/SWEN17_RH2000.txt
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

The Pi needs no submodules, so a plain `git clone` is enough there. See [pi/flow/README.md](pi/flow/README.md) for the camera, the trigger wiring and running it.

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

`firmware/app/geoid_grid.c` is generated: Lantmäteriet's SWEN17_RH2000 grid (in `geoid/`, CC0) cut to a radius around the RTK base, because the whole grid doesn't fit in flash. To make it for your own base:

```bash
python firmware/tools/geoid_cut.py geoid/SWEN17_RH2000.txt --lat <base latitude> --lon <base longitude> --radius-km 100 -o firmware/app/geoid_grid.c
```

Then rebuild, and run `test_geoid` above to check the cut against the source grid. The model only covers Sweden; outside the cut the firmware uses the receiver's own geoid undulation. See [geoid/README.md](geoid/README.md).

## Rules for the code

- **Core 1 runs only the INSLIB filter**, in a plain loop that nothing preempts. Core 0 runs the UART DMA, the sensor parsers, the barometer, Wi-Fi and Bluetooth, written as separate modules with queues between them.
- **Timestamps are taken where the data arrives** (`time_us_64()` in the ISR or DMA-complete handler), not where it is processed.
- **The filter's hot path and the timestamping ISRs live in SRAM** (`__not_in_flash_func` or the linker override); check with `check_ram_path.py` after each build.
- **Every pin, bus instance and baud rate is in `firmware/app/board_pins.h`.** No other file names a GPIO number; drivers get their pins through their config structs.
- **GP16–21 (SPI0) are the W5500 Ethernet option**, driven only while "Ethernet fitted" is on in the web config (always on a plain Pico 2, `PICO_BOARD=pico2`). **ADC input 3 / GP29 must never be read**: the CYW43439 shares it.
- **Drivers** are Pico SDK static libraries in `firmware/drivers/<name>/`, each with its own `CMakeLists.txt`; `firmware/drivers/bmp581` is the pattern. Vendor code is a git submodule in `external/`.
- **The UM980 / UM982 is configured by the firmware at boot.** Never lock one of its ports (`CONFIG RXTYPE` can brick the receiver). Its own firmware is updated with Unicore's UPrecise over the module's USB-C, never from the Pico.
