# Plans

Planning documents for OpenGINS: system architecture, hardware selection (MCU, sensors), sensor fusion design and roadmap.

| Plan | Topic |
|---|---|
| [pico-variants-and-options.md](pico-variants-and-options.md) | Pico 2 or Pico 2 W as a build option; basic unit = TM210 + GNSS, barometer, W5500 (required on a Pico 2), front unit and wheel speed optional; the web page over the W5500 with lwIP on MACRAW, borrowing WIZnet's W5500-EVB-Pico2 lwIP glue |
| [rp2350-feasibility.md](rp2350-feasibility.md) | Pico 2 W / RP2350 CPU budget, serial port layout, Bluetooth output |
| [inslib-nav-suite.md](inslib-nav-suite.md) | INSLIB integration through `nav_suite`: options, epoch building, outputs; innovation diagnostics for tuning (a hook in `ins_fuse()`, host replay first; planned 2026-12-09, no code) |
| [barometer-integration.md](barometer-integration.md) | Barometer integration as built: the goal (a sensible absolute height through a GNSS outage), BMP581 driver and data path, the two INS height sources, what the outputs carry when GNSS is lost, settings, failure handling, every change so far |
| [barometer-height.md](barometer-height.md) | Barometer height: weather drift in an overnight log, why the published height with the barometric INS height was metres off (offset filter sigma, INSLIB soft threshold), the barometer sigma fix, replay with simulated RTK, open tests |
| [imu-tm210.md](imu-tm210.md) | TM210 IMU configuration, protocol, unit/frame conversion and calibration for INSLIB |
| [imu-tm210-config.md](imu-tm210-config.md) | TM210 auto-configuration by the MCU: Setting object, boot check/provision state machine, RAM-then-flash commit |
| [imu-ism330dhcx.md](imu-ism330dhcx.md) | ST ISM330DHCX on Adafruit's breakout as a cheaper alternative to the TM210: I2C0 on the TM210's pins, picked at boot, FIFO with timestamps at 833 Hz, no magnetometer, datasheet start values for INSLIB, calibration and phases (phase 1 code written 2026-12-10, not yet run on hardware) |
| [imu-auto-calibration.md](imu-auto-calibration.md) | Background IMU and magnetometer calibration on core 0 for tractor, survey pole and UAV: observability per platform, prior-based fits, gates, flash record, apply at boot, re-learning the magnetometer after a move |
| [imu-health.md](imu-health.md) | IMU health monitor on core 0: checks of the data (gravity norm, saturation, stuck stream, still gyro bias, vibration, temperature) reported as ok / degraded / bad, ported in idea from localization_zoo `imu_motion_health`; report only at first |
| [gnss-um98x-config.md](gnss-um98x-config.md) | UM980 / UM982 auto-configuration by the MCU: single/dual antenna mode (compile-time default, web override, applied at reboot), per-mode command set, boot check/provision state machine, COM1 shared by commands and RTCM, dual-antenna heading into INSLIB `m.yaw`, receiver firmware builds and what their change logs mean here |
| [gnss-ublox-f9p.md](gnss-ublox-f9p.md) | u-blox ZED-F9P (ArduSimple simpleRTK2B Budget, the common AgOpenGPS receiver) as a second receiver type, single antenna only: datasheet comparison with the UM98x (two bands, 10 Hz RTK without BeiDou), UBX driver and `CFG-VALSET` configuration from the MCU, the AgOpenGPS single-antenna configuration decoded, AiO v26 / AOGConfigOMatic / SparkFun references. Driver in the firmware, run on the Pico through a USB bridge (RTK fixed, INSLIB FULL); UART1 with time pulse and outdoor sigmas to do |
| [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) | W5500 Ethernet, required on a plain Pico 2 ([pico-variants-and-options.md](pico-variants-and-options.md)) (code written 2026-11-20, not yet tested on a W5500; "Ethernet fitted" on the web page), `$PAOGI` output for AgOpenWeb (the true ground point since 2026-11-20), RTCM in |
| [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md) | RTCM from SW Maps (Android NTRIP) over Bluetooth to UM980 COM1; replaces the radio. BLE NUS written for the survey pole (2026-12-04), not yet tried with SW Maps |
| [ntrip-client.md](ntrip-client.md) | NTRIP client on the Pico itself, over the Wi-Fi station or the W5500 (lwIP raw TCP; the W5500's own TCP on a Pico 2 W), after AgOpenWeb's client; raw TCP mode for a base's stream; TCP backpressure into the 2 KB COM1 ring. Phases 1 and 2 written 2026-12-09 (Wi-Fi, and the W5500 on a plain Pico 2), not yet run on a Pico |
| [ntp-server.md](ntp-server.md) | Stratum 1 NTP server on the Pico (core 0) over Wi-Fi and the W5500: UTC from the PPS edge and the receiver's whole-second epoch, crystal rate from the edges, holdover, NTPv4 client/server mode only with a rate cap, `INTn` stamping on the W5500, DHCP option 42 on the AP. Planned 2026-12-08, no code yet |
| [sd-card-logging.md](sd-card-logging.md) | microSD on SPI1 (GP14/15/28, CS GP9) for host-free field logs: the USB log's record stream plus raw TM210 and receiver bytes, RTCM in and a settings snapshot; a shared record builder with USB and SD sinks, FatFs only at file open into a preallocated contiguous file, raw CMD25 sector writes polled from core 0, power-cut safe. Code written 2026-12-09 (builds; not yet run on a card) |
| [remote-log-upload.md](remote-log-upload.md) | Remote diagnostics: SD logs uploaded to a home-LAN server (Docker Compose: FastAPI ingest, PostgreSQL + PostGIS, Grafana) when the unit is on Wi-Fi at home (upload mode by switch or web button, sensors stopped) or in the background over the W5500 while logging; a 1 Hz summary file first, resumable HTTP chunks, the FAT archive bit as the uploaded mark, live heartbeat, map and dashboards, Ed25519-signed remote settings and A/B OTA. Planned 2026-12-11, no code |
| [geoid-formats.md](geoid-formats.md) | Other geoid models: ISG, GTX, GeoTIFF and EGM grids read by `geoid_cut.py`, frame and height-system metadata, then a grid uploaded over the web page into a flash region |
| [teensy41-aio-port.md](teensy41-aio-port.md) | Port to the Teensy 4.1, merged into the AiO v26 "New Dawn" autosteer firmware on the AiO v4.5 board (tractor only): shared C core with a port layer for the Pico and the Teensy, PlatformIO / Arduino with Paul Stoffregen's core, the filter in a low-priority software interrupt fed by a 2 kHz sensor tick and UART DMA, TM171 as the IMU, PPS wired to a Teensy pin, `$PAOGI` through New Dawn's `NAVProcessor`, records in its LittleFS. Phase 0 (the shared core) done and bench-checked 2026-12-06/07; no Teensy code yet |
| [optical-flow-aiding.md](optical-flow-aiding.md) | Optical-flow velocity from a global-shutter camera on a Raspberry Pi: Pi/Pico split, Pico-triggered timing, PIO UART link, height per platform, INSLIB body-velocity input (forked INSLIB, in use), camera choice |
| [front-camera-unit.md](front-camera-unit.md) | Tractor, optional: flow camera at the front on the chassis with its SBC (a Raspberry Pi 5 on the tractor v2), a TM171 and a rangefinder, over UDP to the W5500 or the Pico 2 W's Wi-Fi (found by a broadcast beacon, DHCP or not) with a clock sync instead of trigger wires (powered from 12 V); the TM171 de-rotates the flow, backs up the roof TM210 and gives the cab-suspension roll for the ground point |
| [wheel-odometry-aiding.md](wheel-odometry-aiding.md) | Wheel and radar ground speed on a tractor (ISO 11786 at 130 pulses/m, ISOBUS, a Hall pickup or a quadrature encoder on two inputs) into INSLIB's speed input: one rear wheel corrected with the gyro turn rate, auto-learning of pulses per metre and geometry under RTK (user only wires pulses), field tests live plus a USB log of every sensor and the flow link, input stage, pins; why the steering angle is not fused |
| [nhc-zupt-aiding.md](nhc-zupt-aiding.md) | Non-holonomic (lateral) and standstill aiding for GNSS dropouts: INSLIB's existing NHC and auto-ZUPT, off/unwired in the firmware today; replay test with masked GNSS, tuning, wheel-stop zero-velocity; other sensors considered |
| [dead-reckoning.md](dead-reckoning.md) | Position drift through 1–60 s GNSS outages, from an error model (estimates, not replays): TM210, one and three ISM330DHCX, Murata SCH16T-K01, free-inertial, NHC, optical flow, wheel pulses and flow + wheel; a measured speed buys more than a better IMU on the tractor |
| [rodless-pole.md](rodless-pole.md) | Survey pole without a rod: a TF-Luna under the antenna, looking down the pole axis, sets the pole length live for hand-held GIS mapping (5–10 cm); a web setting, no position without a good range |
| [pole-tilt-aiding.md](pole-tilt-aiding.md) | Survey pole: heading and tilt from the natural sway of a planted pole (planted-tip detector, tip constraint into INSLIB, linear yaw fix per episode, magnetometer trust gate), after the Leica GS18 T and Wuhan tilt-RTK papers in `docs/survey-pole/` |
| [rtos-decision.md](rtos-decision.md) | Bare metal on the MCU, no FreeRTOS (decided 2026-12-07) |
| [web-config-server.md](web-config-server.md) | Web config and diagnostics: always on in development (station on `MyWiFi`), open AP `OpenGINS` as the fallback, GPIO22 switch for production (both built); flash memory layout with the hot path in SRAM |

## On hold
These plans are not part of the current build, but they are kept for later.

| Plan | Topic |
|---|---|
| [rock4se-camera-dkms.md](rock4se-camera-dkms.md) | Not implemented (the tractor unit moved to a Raspberry Pi 5). OV9281 on a ROCK 4SE without a custom kernel: the out-of-tree `rkisp1` and patched `ov9282` under DKMS, a boot service for the capture pipeline and the CPU governor, why not a kernel build |

## Alternatives evaluated
Comparison studies of other parts and layouts. None is in the build; they record why the current choice was made and what a change would cost.

| Plan | Topic |
|---|---|
| [esp32-p4-feasibility.md](esp32-p4-feasibility.md) | ESP32-P4 as an alternative MCU |
| [esp32-s3-feasibility.md](esp32-s3-feasibility.md) | ESP32-S3 as an alternative MCU: CPU budget, UART count, Wi-Fi/BLE, risks |
| [esp32-s3-wifi-companion.md](esp32-s3-wifi-companion.md) | Plain Pico 2 + ESP32-S3 as Wi-Fi/BLE companion: link, protocol, split of work |
| [pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md) | Plain Pico 2 + Pi Zero 2 W as Linux companion over USB: split of work, RTCM into COM2, stratum 1 NTP, SWD debug rig, serial over TCP to the receiver |
| [imu-adis16465-vs-tm210.md](imu-adis16465-vs-tm210.md) | ADIS16465-2 as an alternative IMU: datasheet comparison, system effect, firmware impact |
| [gnss-mosaic-x5-vs-um980.md](gnss-mosaic-x5-vs-um980.md) | Septentrio mosaic-X5 as an alternative GNSS receiver: datasheet comparison, system effect, firmware impact |
