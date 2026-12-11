# firmware/esp32p4_flow/CLAUDE.md

Optical flow on an ESP32-P4, as a possible replacement for the SBC in the front camera unit (`plans/front-camera-unit.md`). This loads with the root `CLAUDE.md` and `firmware/CLAUDE.md`. Those files' Pico rules (core split, `board_pins.h`, `check_ram_path.py`, the Pico CMake build) don't apply here: this folder holds ESP-IDF projects, outside the Pico build.

The P4 captures an OV9281 global-shutter camera over MIPI CSI and computes the flow between frames with SIMD code on its PIE unit. It sends the result over Ethernet as `common/flow_link.h` frames, so the Pico can take it in place of the Pi's (`pi/flow/`). `README.md` here has the design, every measurement so far and the next steps. Keep it updated with each result.

There are two ESP-IDF projects that share one component:
- **This folder (`main/`, `p4_flow_bench`):** a CPU benchmark on synthetic frames with a known sub-pixel shift (`main/synth.c`). It times every flow variant at 64×64, 160×120 and 320×200, frames in SRAM or PSRAM, on one core or split across two. The algorithms run are picked by `ALG_MASK` in `main/main.c`.
- **`cam/` (`p4_flow_cam`):** the live camera app. It streams the OV9281, runs SAD-PIE and LK-PIE on a 160×120 centre crop of every frame, prints a status line once a second, and sends `FLOW_MSG_FLOW` UDP frames with the clock sync (`cam/main/net.c`). Its settings (focal length, UDP destination and port, static IP) are under "P4 flow camera" in menuconfig (`cam/main/Kconfig.projbuild`).
- **`components/flow/`** holds the flow code both projects use:
  - `flow_sad.c` with `sad_pie.S`: PX4FLOW-style block matching;
  - `flow_lk.c` with `lk_pie.S` and `det_pie.S`: pyramidal Lucas-Kanade and Shi-Tomasi detection, in float, fixed-point and PIE versions;
  - `par.c`: splits one frame's work between the calling core and a worker on core 0;
  - `pie_probe.*`: boot probes of the PIE instructions.

  Its CMake adds the repo's `common/` to the include path for `flow_link.h`.

## Hardware

- **Board:** Waveshare ESP32-P4-ETH: ESP32-P4NRW32X, 32 MB flash, 32 MB in-package PSRAM, 2-lane MIPI CSI on a 22-pin connector, IP101 Ethernet PHY on the internal EMAC, a CH343 USB-serial chip on the USB-C port.
  - The one on the bench is **chip rev v1.3**, so it runs at 360 MHz; v3.x chips run at 400 MHz. Check with `esptool --port COMx chip-id`.
  - If the board fails to enumerate ("device descriptor request failed"), try another USB-C cable before suspecting the hardware.
- **Camera:** INNO-MAKER CAM-MIPI9281RAW-V2 (OV9281, mono, global shutter), 640×400 RAW8 at 100 fps.
  - Its 15-pin Raspberry Pi connector needs a 15-to-22-pin cable to the board.
  - SCCB (camera I2C) on GPIO 8 (SCL) and 7 (SDA), 7-bit address 0x60, which needs `CONFIG_CAMERA_OV9281_SID_LOW`.
- **Ethernet:** SMI on GPIO 31 (MDC) and 52 (MDIO), PHY reset on GPIO 51, PHY address 1, the RMII pins and clock at the EMAC defaults. DHCP by default, or a static address on the cab network (192.168.5.130).

These pins live in the ESP-IDF sources here, not in `firmware/app/board_pins.h` (that file is the Pico's).

## Build, flash, run (Windows PC, PowerShell)

ESP-IDF 6.2 is installed through EIM. Activate it first in each shell:

```powershell
. C:\Espressif\tools\Microsoft.master.PowerShell_profile.ps1
```

Run `idf.py` in this folder (benchmark) or in `cam/` (camera app). The chip revision is chosen with an extra defaults file: `sdkconfig.defaults.rev1` (v1.x, this board) or `.rev3`. A build for one revision does not run on the other. Delete `sdkconfig` when switching, or after changing `sdkconfig.defaults`, since the defaults only apply to a fresh `sdkconfig`.

```powershell
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.rev1" build
```

For the camera app, use `../sdkconfig.defaults.rev1` from `cam/`. Flash with `idf.py -p COMx flash`. Capturing output works better with the tools than with `idf.py monitor`:
- `python tools\capture.py COMx out.txt [timeout_s] [baud]` resets the board and logs until `done` (the benchmark prints it at the end) or the timeout. The benchmark's console runs at 115200 baud, the camera app's at **921600**.
- `python tools\thumb_from_log.py log.txt out.png [--stretch]` turns the camera app's hex `THUMB` block into a PNG.
- `python tools\plot_motion.py log.txt out.png` plots the camera app's 10 Hz `P` path lines (SAD against LK).
- `python tools\flow_udp_listen.py 15 --cam <board IP>` plays the Pico. It sends `FLOW_MSG_TIME_REQ`, after which the board sends its frames to the PC, and it checks CRC, sequence gaps and the clock-sync round trip. Without `--cam` the PC's firewall drops the board's broadcast frames. Don't change firewall settings to get around this.

There are no host tests here. Correctness is checked on the board: the self-tests print `PIE SAD self-test: ok` and `PIE LK kernel self-test: ok` at boot (PIE against C, bit-exact). The benchmark's `rms_px` column compares each result with the synthetic truth. Run the full benchmark table (about 20 minutes) after changing shared flow code, and save the output under `results/` with a dated name. `results/` is left out of the public export.

## Writing PIE code

- **Documentation:** there is no public ISA manual. The mnemonics and operand forms are in `C:\esp\master\esp-idf\components\esp_gdbstub\test_gdbstub_host\rv_decode\xesppie.S`. Behaviour that matters is checked by `pie_probe.c` at boot: unaligned loads through `ld.128.usar` + `src.q`, `vzip.8` widening, `vmul.s16` shifting right by SAR with floor and saturation, and the `vmulas.*.xacc` dot product (XACC is 40 bits; read it with `movx.r.xacc.l` and `.h`).
- **Registers:** PIE instructions only take **x8–x15** (s0, s1, a0–a5) as address or scalar operands. `t*` registers fail to assemble with "illegal operands". If all of a0–a5 hold arguments, save s0 on the stack (see `det_pie_prod3`).
- **Alignment:** PIE loads and stores ignore the low address bits, so a misaligned pointer silently reads the wrong data. Keep buffers 16-byte aligned, or go through `usar`/`src.q`. Images read by the kernels need slack after the last row (`img_alloc_border` adds 64 bytes).
- **Kernel style:** each kernel gets a C reference and a boot self-test that compares them bit for bit, as `sad_pie_selftest` and `lk_pie_selftest` do.
- **Builds:** both projects build with `MINIMAL_BUILD`, so a component used from `main` must be listed in its `PRIV_REQUIRES`. Leaving out `esp_psram`, for example, silently drops PSRAM.

## Rules shared with the rest of the repo

- `flow_link.h` is the repo's `common/flow_link.h`, used directly. A change to it also touches `pi/flow/python/flow_link.py` and the tests on both sides (root `CLAUDE.md`), and `tools/flow_udp_listen.py` here decodes the same frames.
- The camera unit's conventions follow `pi/flow`:
  - UDP port 5800 (`APP_ETH_FRONT_PORT` on the Pico);
  - displacement in normalised image units (pixels ÷ focal length, nominally 467 px at 640 wide);
  - 1-sigma = 1.2533 × MAD / √n;
  - the unit's own clock (`esp_timer`) in `pi_time_us` and in `FLOW_MSG_TIME_RESP`.

  Frames go to the clock-sync requester once one has asked.
- Figures in the README are measured on the rev v1.3 board at 360 MHz unless marked as estimates. Keep that distinction when adding numbers.

## Where to find documentation

- **Board:** <https://docs.waveshare.com/ESP32-P4-ETH>, and Waveshare's ESP32-P4-Platform example repo:
  - `config/esp32p4_rev*.defaults` is the source of the rev files;
  - `examples/esp-idf/11_ethernetbasic` has the Ethernet pins;
  - `examples/esp-idf/16_video_lcd_display` and `17_simple_video_server` are camera examples.
- **Camera driver:** Espressif `esp_video` 2.6 and `esp_cam_sensor` 2.7, fetched into `cam/managed_components/`. The OV9281 driver, with its exposure and gain limits and its formats, is `espressif__esp_cam_sensor/sensors/ov9281/`. The CSI format and ISP-bypass logic is in `espressif__esp_video/src/device/esp_video_csi_format.c`. Requesting `V4L2_PIX_FMT_SBGGR8` gives raw mono bytes.
- **Camera module:** INNO-MAKER's repo with the user manual and trigger tools is `external/CAM-OV9281RAW-V2`.
- **The system it feeds:** `plans/optical-flow-aiding.md` and `plans/front-camera-unit.md`; `pi/flow/` is the Pi implementation this replaces, the reference for settings and message filling. `plans/esp32-p4-feasibility.md` is the older question of running the filter itself on a P4.
- **ESP-IDF:** `C:\esp\master\esp-idf` (v6.2); the toolchain is under `C:\Espressif\tools`.
