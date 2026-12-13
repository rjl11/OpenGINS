# Teensy 4.1 port: the INS merged into the AiO autosteer firmware

> **Status: planned 2026-12-06; Phase 0 (the shared core, below) written 2026-12-06, host-tested, built for both Picos and bench-checked 2026-12-06/07 (below). No Teensy code yet.** Decisions taken with the user on 2026-12-06 are marked "(decided)"; the last four are in "Answers from the user" at the end. Everything else is a proposal for the builder to confirm or change. Figures marked "estimate" are not measured.

## Context
The AgOpenGPS "All-in-One" (AiO) boards carry a Teensy 4.1 that runs the autosteer and talks to AgOpenGPS / AgOpenWeb over Ethernet. This plan ports our firmware (INSLIB `nav_suite`, the receiver drivers, the calibration, `$PAOGI`) from the Pico 2 W to that Teensy. The INS runs **inside the autosteer firmware** on the AiO v4.5 board, so one board gives AgOpenGPS an INS solution with no separate unit.

Scope (decided):
- **Only the AiO board, only the tractor platform.** No standalone Teensy unit, no survey pole, no UAV. The Pico stays the target for those.
- **Merged with the autosteer** (decided), not replacing it.
- **The autosteer firmware is AiO v26 "New Dawn"** (decided): https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26 (GPL-3.0, commit `2551bff` read 2026-11-10 by the other plans, `main` read again 2026-12-06).
- **PlatformIO with the Arduino framework** (decided), like New Dawn: Paul Stoffregen's `cores/teensy4` and libraries (https://github.com/PaulStoffregen), no NXP SDK.
- **One shared core** (decided): the platform-free code is shared by the Pico and the Teensy builds from this repo, not forked.
- **IMU on the AiO: the TM171** (decided), configured for raw output at a high rate. Not the TM210, and not the BNO085 (in RVC mode it gives angles and acceleration at 100 Hz, no raw gyro, which INSLIB can't use).
- **GNSS PPS wired to a free Teensy pin** (decided), timed as on the Pico.
- **The filter runs in a low-priority software interrupt** (decided), not in New Dawn's scheduler and not under an RTOS.

Related plans: [rtos-decision.md](rtos-decision.md) (the core split this replaces on the Teensy), [inslib-nav-suite.md](inslib-nav-suite.md), [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) (`$PAOGI`, the AiO firmwares as references), [imu-tm210-config.md](imu-tm210-config.md) (EasyProfile, the TM171 cross-checks), [front-camera-unit.md](front-camera-unit.md) (the TM171 reader on the Pi, the front unit over UDP), [gnss-um98x-config.md](gnss-um98x-config.md), [gnss-ublox-f9p.md](gnss-ublox-f9p.md), [imu-auto-calibration.md](imu-auto-calibration.md), [ntrip-client.md](ntrip-client.md).

Sources read on 2026-12-06 (facts, no code taken, except where the plan says New Dawn's own files are edited):
- New Dawn: `platformio.ini`, `src/main.cpp`, `CLAUDE.md`, `docs/ARCHITECTURE_OVERVIEW.md`, `docs/COMMUNICATION_AND_NETWORKING.md`, `knowledge/HARDWARE_OWNERSHIP_MATRIX.md`, `knowledge/eeprom_layout.txt`, `lib/aio_config/HardwareManager.h`, `lib/aio_navigation/NAVProcessor.cpp`, `lib/aio_navigation/GNSSProcessor.h`, `lib/aio_autosteer/AutosteerProcessor.cpp` (first 40 KB), `lib/aio_system/SerialGlobals.h`, `lib/QNEthernet/library.json`, the issue list.
- AiO v4.5 firmware: https://github.com/renatorgr/Boards, `Firmware/v4.5_AiO_WEB/v4.5_AiO_WEB.ino` (the serial map and LEDs); `AgOpenGPS-Official/Boards`, `TeensyModules/AIO Standard v4` and `AIO Micro v4` (folder lists only; the v4.5 PCB files were not opened). The pins come from the AiO V4.1 Standard schematic and the V4.1 firmware in the local `AgOpenGPS_Boards` clone ("The AiO v4 Standard board: pins").
- PJRC: https://www.pjrc.com/store/teensy41.html (memory, timers, Ethernet), https://www.pjrc.com/teensy/td_uart.html, https://www.pjrc.com/teensy/td_timing_IntervalTimer.html; `PaulStoffregen/cores/teensy4`: `HardwareSerial.h/.cpp`, `HardwareSerial7.cpp`, `DMAChannel.h`, `interrupt.c`, `IntervalTimer.h`, `usb_serial.h`, `avr/eeprom.h`, `eeprom.c`, `clockspeed.c`, `Makefile`.
- QNEthernet: https://github.com/ssilverman/QNEthernet README (AGPL-3.0-or-later; New Dawn vendors 0.26.0).

## What New Dawn is (facts from its code)
- **Build:** PlatformIO only, `[env:teensy41]`, `platform = teensy` (unpinned; the last fix was for platform 6.0.0, GCC 15), `framework = arduino`, `-Os`, `-fno-exceptions -fno-rtti`, `--gc-sections`. Libraries are vendored under `lib/` (QNEthernet 0.26.0, FlexCAN_T4, ArduinoJson, FlasherX); there are no `lib_deps`. There is no `.ino`. Helper scripts `copy_hex.py` and `to_bin.py`.
- **Run model:** `loop()` only calls `scheduler.run()`, a cooperative `SimpleScheduler`:
  - every pass: `Ethernet.loop`, the network and UDP polls, GPS1 and GPS2 serial (one byte per pass, issue #49), the IMU, the ADC, the Wi-Fi bridge link, RTCM, the encoder, machine, PWM and the kickout monitor;
  - 100 Hz: `AutosteerProcessor::process()`, the web client and the web telemetry;
  - 50 Hz: the motor driver and PGN 237;
  - 10 Hz: LEDs, the network check, PGN 250, `CommandHandler`, GVRET;
  - 1 Hz: the status log.
  No interrupt work of its own was found. Issue #46: no watchdog, and the web server and I2C can block the loop.
- **Navigation output:** `NAVProcessor` builds `$PANDA` (single antenna + IMU) or `$PAOGI` (dual antenna or a receiver INS: `hasDualHeading || hasINS` in `GNSSData`) and sends it by UDP from the GNSS position callback, once per fix. In `$PAOGI` it takes the heading from `dualHeading`, the roll from `dualRoll` and the pitch from `insPitch`. It does not use `insRoll` or `insHeading`.
- **Autosteer inputs:** speed, guidance on/off and the target angle come from AgOpenGPS in PGN 254 over UDP. The actual wheel angle is local (WAS on the Teensy ADC, a tractor's CAN, or the "virtual WAS" `WheelAngleFusion` when `getINSUseFusion()` is set). The virtual WAS is the only autosteer code that reads the GNSS and IMU processors directly.
- **Networking:** QNEthernet, static 192.168.5.126 by default, PGN traffic on UDP 8888, RTCM on its own UDP socket (2233), each with an 8-datagram queue (fix for issue #32). Custom `SimpleHTTPServer` / `SimpleWebManager` on port 80, with pages as PROGMEM strings in `lib/aio_system/web_pages/`, a WebSocket at `/ws`, and OTA through FlasherX (unauthenticated, issue #48).
- **Storage:** `ConfigManager` in EEPROM emulation with fixed ranges (`knowledge/eeprom_layout.txt`), including **700–1199 "INS config"**. The CAN configurations are in LittleFS (`CANConfigStorage`).
- **Board:** it targets the AiO v26 board. Pins are in `lib/aio_config/HardwareManager.h` (WAS A15, current A13, pressure A12, work A17, steer button 2, kickout 3, sleep 4, PWM 5 and 6, speed pulse 33 and 37, buzzer 36). The serial map lives in `SerialManager.cpp` (not read). The docs give two different serial tables, so it is unverified. One of them is GPS1 Serial5, GPS2 Serial8, radio Serial3, IMU Serial4, RS232 Serial7, Wi-Fi bridge Serial2, Keya Serial1.
- **No AiO v4.5 support** was found.

### The AiO v4 Standard board: pins
Sources, read 2026-12-06 from the local clone `AgOpenGPS_Boards` (gunicsba's fork, commit `f57c395`), which carries the board files and a firmware that runs on these boards:
- the schematic `TeensyModules/4.1 STD/Schematic_AiO V4.1 STD_RELEASE_230619/` (`main`, `GPS` and `IMU` sheets; AiO V4.1 Standard, 2023-06-19, the Gerber is named V4.2);
- the firmware `TeensyModules/V4.1/Firmware/Autosteer_gps_teensy_v4_1/` (`Autosteer_gps_teensy_v4_1.ino`, `Autosteer.ino`, `zBoard.ino`, `zCan.ino`, `TM171.ino`, `MachineHydraulicLift.ino`; GPL-3.0-or-later). It is the AgOpenGPS V4.1 Teensy firmware with a web page, TM171 support and the Keya / Allynav / FJD motors, partly ported from the renatorgr v4.5 firmware.

The bench board is a v4.5 Standard. **No v4.5 schematic is at hand**, so the table assumes the v4.5 keeps the V4.1 / V4.2 Standard's Teensy pin-out. The firmware runs on both, which supports that, but check each wire on the board (the gate, step 1).

| Teensy pin | Use on the AiO v4 Std | Notes |
|---|---|---|
| 0 / 1 | Serial1, not used | the firmware offers it as a free port (`zBoard.ino`) |
| 2 / 3 | PWM1 / PWM2 (steer motor driver) | `PWM1_LPWM`, `PWM2_RPWM`, 490 Hz |
| 4 | DIR / enable | `DIR1_RL_ENABLE` |
| 5, 6, 9, 10, 11, 12, 13 | LEDs: power, Ethernet, GPS red / green, autosteer standby / active, GGA (on-board LED) | through 330 Ω on the board |
| 7 / 8 | Serial2: the second receiver's socket (P3, "RelPosNED") | |
| 14 / 15 | Serial3: the XBee radio | solder jumper SJ2 / header H1 can send the radio to the F9P's UART2 instead |
| 16 / 17 | Wire1 (SCL1 / SDA1): the ADS1115 for the WAS | through a level shifter (`SCL_LV`, `SDA_LV`); the board's 5 V WAS supply comes from its own 7805 |
| 18 / 19 | Wire (SDA0 / SCL0): the BNO085 socket in I2C mode, 2.2 kΩ pull-ups | |
| 20 | TX5: **not routed** | must be hand-wired to the TM171's RXD to configure it (`TM171.ino`, header comment) |
| 21 | RX5: the IMU socket's data line | solder jumper SJ1 picks RX5 or the I2C SDA; set to RX5 for a TM171 or a BNO085 in RVC mode |
| 22 / 23 | CAN1 (CTX1 / CRX1) | labelled `CANTX1` / `CANRX1` on the main sheet |
| 24 | A10: pressure sensor | which is why Serial6 is not offered |
| 26 / 27 / 38 | A12 / A13 / A14 on the Ampseal: hydraulic lift outputs in that firmware's option | |
| 28 / 29 | **Serial7: the main receiver (P2, "F9P_PVT", an Arduino-shield socket for the simpleRTK2B)** | the shield's D0 / D1 |
| 30 / 31 | CAN3 (CRX3 / CTX3) through the board's transceiver: the Keya motor, 250 kbit/s | `zCan.ino` |
| 32 | steer switch | input pull-up |
| 34 | work switch | which is why Serial8 is not offered |
| 36 | speed pulse out | `tone()` |
| 37 | remote switch | |
| 39 / 40 | A15 / A16 on header U8 | not used by that firmware |
| 41 | A17: current sensor | |
| 25, 33, 35 | not used by that firmware | whether they reach a header or pad: check on the board |

- **GNSS socket:** the simpleRTK2B is plugged in as an Arduino shield. Only its D0 / D1 (UART1 → Serial7) and D2 (its UART2 TX, to the radio jumper) are wired. **Its time pulse (`TPS`) is not connected**, and D3–D7 are left open.
- **IMU socket:**
  - It is the BNO085 footprint. Only RX5 is wired (pin 21, through SJ1) and its supply is 3.3 V.
  - The TM171 datasheet gives 5 V at 80 mA ([front-camera-unit.md](front-camera-unit.md), the sensor table). **Check** how a TM171 is powered on this board, and whether its UART levels suit the Teensy's 3.3 V.
  - The trace runs straight to the Teensy through a solder jumper, with no level shifter or filter, so 921600 should pass (to confirm on the bench).
- **Second receiver** on Serial2 and the XBee on Serial3: not used by the INS. They stay New Dawn's.

### What this means for the New Dawn board profile
The v4 Standard and the v26 differ in more than the serial map:
- **WAS:** the v4 Std reads it through the ADS1115 on Wire1; the v26 reads it on the Teensy ADC (A15).
- **Motor and switches:** PWM is on 2 / 3 on the v4 Std and on 5 / 6 on the v26. The steer switch is on 32 against the v26's button on 2.
- **LEDs:** driven directly from pins on the v4 Std; the v26 uses a PCA9685 at 0x70.
- **Serial ports:** GPS1 is Serial7, not Serial5.

So edit 1 is a real board profile: an ADS1115 WAS reader, other pins, and LEDs on GPIO. The gate before phase 1 decides whether that's worth it.

A fact for that decision: the V4.1 firmware above already runs this board with a web page, the TM171, and the motors on CAN3. If New Dawn fails the gate, it is a third candidate besides the renatorgr v4.5 firmware and an AiO v26 board. It's an Arduino `.ino` sketch, so it would bring back the build question.

## Teensy 4.1 facts this plan relies on
From PJRC and Paul Stoffregen's `cores/teensy4`, unless marked otherwise:
- **CPU:** Cortex-M7 at 600 MHz, an FPU for single and double precision (`-mfpu=fpv5-d16`), 32 KB I-cache and 32 KB D-cache, and the DWT cycle counter `ARM_DWT_CYCCNT` (wraps every 7.16 s at 600 MHz). The RP2350's M33 has no DWT, so `cpu_load.h` had to use SysTick; the Teensy core owns SysTick for `millis()`.
- **Memory:**
  - RAM1 is 512 KB of tightly coupled memory (ITCM for code + DTCM for data and the stack). **All code goes to ITCM by default** unless it is marked `FLASHMEM`. Initialised data, and `const` data not marked `PROGMEM`, also goes to RAM1. The stack is what RAM1 has left. ITCM is allocated in 32 KB steps.
  - RAM2 is 512 KB of OCRAM (`DMAMEM`, plus the heap). It can't be initialised.
  - Flash is 8 MB, with the top 256 KB taken by EEPROM emulation and the restore program. Optional PSRAM (`EXTMEM`).
  - This is the **opposite of the Pico**: there the hot path must be moved into SRAM; here everything is in RAM unless moved out, and the risk is running out of RAM1.
- **UARTs:**
  - Eight LPUARTs, each with **4-byte FIFOs**. `HardwareSerial` is interrupt driven (watermark 2) with ring buffers of 64 bytes RX and 40 bytes TX on Serial7 by default; `addMemoryForRead/Write` adds more.
  - Serial7's IRQ priority is 64. The usual limit is 6 Mbit/s.
  - The core has **no UART DMA and no receive timestamps**.
  - `write()` from an ISR at a higher urgency than the UART's own may spin (from reading `HardwareSerial.cpp`).
- **Interrupts:**
  - NVIC priorities run from 0 (most urgent) to 255; most default to 128.
  - `IntervalTimer`: four PIT channels share **one** IRQ, which runs at the most urgent priority among the active timers.
  - `attachInterrupt()` on GPIO6–9 goes through one shared handler (`irq_gpio6789`, in ITCM) with no priority set in `interrupt.c`.
  - `DMAChannel` (32 channels) can attach an ISR with a priority.
- **Flash writes:** the EEPROM emulation writes an append log in 4 KB sectors and **disables interrupts during each flash write and erase**. Program-flash LittleFS (`LittleFS_Program`, https://github.com/PaulStoffregen/LittleFS) writes the same QSPI flash. How long interrupts stay off for a sector erase is not measured (QSPI sector erases take tens of milliseconds, estimate).
- **USB:** `USB_DUAL_SERIAL` / `USB_TRIPLE_SERIAL` give more CDC ports. New Dawn declares `SerialUSB1/2`, so it already builds with more than one.
- **Ethernet:** 10/100 with an on-board DP83825 PHY. QNEthernet is polled from `yield()` / `Ethernet.loop()` and **must not be called from an ISR or from two contexts**. Paul's own `Ethernet` library is for WIZnet chips only.

## Licences
- Our repo is GPL-3.0-or-later with a section 7 exception for the Pico's `cyw43-driver` and BTstack (`LICENSE-EXCEPTION.md`); that exception is not needed on the Teensy.
- New Dawn is GPL-3.0, so its files can be edited and combined.
- QNEthernet is AGPL-3.0-or-later. GPL-3.0 section 13 allows combining it with GPL-3.0 code; the combined firmware then carries the AGPL's network clause for the QNEthernet part (offer the source to network users; the web page's "about" line can link it).
- Paul's core and libraries are MIT-style.
- No licence blocks the merge. The builder records this in `README.md`, "Licence", when the code lands.

## Architecture on the Teensy

### Execution contexts (replaces "core 0 / core 1")
| Context | Priority (0 = most urgent) | What runs | Must not |
|---|---|---|---|
| PPS edge | 16 (estimate, tune) | timestamp the edge only | anything else |
| UART DMA (if used) | none: DMA has no per-byte IRQ | — | — |
| **Sensor tick**, `IntervalTimer` at 2 kHz | 48 | snapshot the UART DMA rings with a time, run the TM171 and GNSS parsers and their state machines, push the raw samples and epochs to the filter's input queues, pend the filter interrupt | block, call QNEthernet, call `Serial*.write()` |
| New Dawn's UART IRQs (radio, GPS2, RS232) and USB | 64 / their defaults | unchanged | — |
| **Filter**, a software interrupt on a spare NVIC vector | 224 | first the per-sample glue that core 0 does today between the parsers and `nav_push_*()` (below, "Glue between parser and filter"), then what core 1 does today (`nav_core1.c`): one `nav_suite_update()` per IMU sample, the no-IMU epoch every 50 ms, publish every 100 ms | call anything but INSLIB, the glue and the queues |
| Thread mode (`loop()`) | — | New Dawn's scheduler plus our "core 0" modules as scheduler tasks: calibration, settings, status, `$PAOGI`, RTCM routing, the front unit link, the web pages | call INSLIB |

- **Glue between parser and filter.** On the Pico, `main.c` does more than forward samples (before Phase 0 in `main.c`; now `glue_gnss()`, `glue_heading()` and `glue_imu_to_nav()` in `firmware/core/ins_glue.c`):
  - per IMU sample: `imu_calib_push()` (raw, to the solvers), `imu_calib_correct()` on the gyro, the roof / front IMU source gate, `field_io_imu()`, `usb_log_imu()`, `paogi_gyro()`, `noise_push()`;
  - per GNSS epoch: the sigma floors per fix type, `imu_calib_gnss_heading()`, `imu_calib_set_position()`;
  - per dual-antenna heading: the baseline-length median gate.

  The INS input has to keep flowing while New Dawn's loop is blocked; that is why the filter runs in an interrupt (builder's call, from the decision for a software interrupt). So on the Teensy the glue that changes what INSLIB gets (the gyro correction, the source gate, the sigma floors, the baseline gate) runs in the filter interrupt, just before `nav_suite_update()`:
  - The correction reads a calibration set that thread mode publishes **double-buffered**: the solvers write the spare copy, then flip an index; the filter interrupt reads the index once per sample. No lock is needed, and the correction code (`imu_calib_correct()` and what it calls) stays in ITCM, not in the `FLASHMEM` cold set.
  - Everything that only watches the samples (`imu_calib_push()`, `imu_calib_gnss_heading()`, `imu_calib_set_position()`, `field_io_imu()`, `usb_log_imu()`, `paogi_gyro()`, `noise_push()`) gets a copy through a **tap queue** from the filter interrupt to thread mode and runs there, as on the Pico's core 0. When the loop is blocked the tap queue overflows and drops; the filter isn't affected. The drops are counted and shown.
  - Phase 0 moves this glue out of `main.c` into `firmware/core/ins_glue.c` (`glue_imu()`, `glue_gnss()`, `glue_heading()`, each split into its filter part and its tap part), so both platforms run the same code: the Pico still calls both parts on core 0.
- **Why a sensor tick and not the UART IRQs:**
  - With DMA, nothing interrupts per byte (the next section).
  - A fixed 2 kHz tick bounds the timestamp error of a GNSS frame to 0.5 ms. The IMU doesn't depend on it, because its samples carry the TM171's own clock (as the TM210's do, `tm210.c`, the smallest-offset mapping).
  - It also keeps the filter's input flowing while New Dawn's loop is blocked (issue #46).
- **Why the filter is below everything but thread mode:**
  - A slow update (1.6 ms worst on the Pico, about 0.4 ms on the M7, estimate) may be preempted by the sensor tick and the UARTs, and that is fine: the queues absorb it, as they do between the cores today.
  - It preempts `loop()`, so a blocking web request can't stop the INS.
- **The spare vector:** an NVIC interrupt with no peripheral driving it, set with `attachInterruptVector()` and `NVIC_SET_PRIORITY()`, pended with `NVIC_SET_PENDING()`. Which IRQ number: the builder picks one that neither the core nor New Dawn's libraries use (for example a second GPT, or a FlexPWM that is unused on the AiO). Record it in `board_teensy.h`.
- **`IntervalTimer` priority:**
  - The PIT IRQ is shared, so if New Dawn or one of its libraries ever starts a PIT timer, it runs at our priority 48.
  - Grep New Dawn's `lib/` for `IntervalTimer` when merging.
  - If one is found, use GPT1 for the tick instead (its own IRQ).
- **Masking:** short critical sections use `BASEPRI` set to mask priorities 32 and below the most urgent, never `__disable_irq()`, so the PPS edge is never held off. The port layer gives `port_irq_save()` / `port_irq_restore()` (`core/port/port.h`, as built in Phase 0; on the Teensy they set and restore `BASEPRI`).

### Time base
- `port_time_us()`: a 64-bit microsecond clock that every context reads.
- Proposal: GPT2 free-running at 24 MHz (or 1 MHz with the prescaler), 32 bits, extended to 64 bits by a rollover count kept in the sensor tick (rolls every 179 s at 24 MHz, so a 2 kHz tick can't miss one).
- Not `micros()`: it is built on the SysTick count plus the cycle counter, and its behaviour across contexts wasn't checked.
- Not the cycle counter alone: it changes rate with `set_arm_clock()`, wraps every 7 s, and is the profiler.
- The PPS ISR reads the same clock.
- Bench check: PPS-to-PPS intervals over 10 minutes, with the spread and the drift in ppm (phase 3).

### UART receive with DMA
- On the Pico every sensor port is a DMA ring polled with a snapshot (`uart_dma.c`). The Teensy keeps that model: a Teensy back end of `uart_dma` that sets up the LPUART RX DMA request through `DMAChannel` (Paul's class; the DMAMUX source per LPUART) into a power-of-two ring in `DMAMEM`, with the snapshot (the DMA write index plus `port_time_us()`) taken in the sensor tick.
- TX stays a software ring that the sensor tick moves into the LPUART FIFO, or a second DMA channel.
- Our two ports are **never** opened with `SerialN.begin()`, so the core's `HardwareSerial` ISR doesn't take the LPUART.
- **Why not `HardwareSerial`:** it has no timestamps, its 4-byte FIFO interrupts every 2 bytes, its rings must be read often, and its `write()` can spin in an ISR. A DMA ring keeps the drivers' byte handling unchanged (the parsers read `uart_dma_getc()` after a snapshot, as on the Pico).
- **Fallback** if the LPUART DMA setup proves hard: `HardwareSerial` with `addMemoryForRead()` (4 KB per port) read only from the sensor tick, with the tick's time as the snapshot. Same driver API, a slightly larger timestamp error (one tick).
- **Which ports, v4.5:**
  - GNSS on Serial7 at 460800 (`UM980_BAUD` today) for COM1 commands, logs and RTCM.
  - TM171 on Serial5, raised from 115200 to 921600. The IMU socket's RX5 runs straight to the Teensy through solder jumper SJ1 (V4.1 Std schematic), so no level shifter or filter should limit it. TX5 (pin 20) must be hand-wired to the TM171's RXD, or the TM171 can't be configured (above, the pin table). If the line still doesn't pass 921600 on the bench, run at the highest rate it passes and lower the TM171 output rate to fit (raw packets are 40 bytes + 7 framing bytes; 800 Hz is about 37.6 kB/s, so 460800 baud carries it with 18 % margin, estimate).

### Queues and shared data
- **Queues:**
  - Pico: `queue_t` (spin-locked, multicore).
  - Teensy: a ring with a `port_irq_save()`-guarded push and pop, generic over the item size.
  - Producers are the sensor tick (TM171, GNSS) and thread mode (front unit IMU batches, flow speed); the consumer is the filter interrupt.
  - The core code calls `nav_queue_*` through the port layer and never sees the difference.
- **Published output:** `nav_output_t` is about 300 bytes (estimate), written every 100 ms by the filter interrupt and read by thread mode. A sequence counter (seqlock) with a retry on the reader's side; the writer never waits.
- **64-bit times** in shared structs are read under the lock or through the seqlock. The M7 has no atomic 64-bit load.
- **Lockout during flash writes:**
  - Pico: core 1 is paused through `multicore_lockout`.
  - Teensy: interrupts are off anyway while the flash is written, and the code runs from ITCM, so nothing to do. The DMA rings keep receiving.
  - Sizing rule: the IMU and GNSS DMA rings and the IMU queue must hold the longest interrupts-off window. 4 KB per DMA ring is about 100 ms of the TM171 at 800 Hz. **Measure** the longest erase on the bench (phase 3) and size the rings for twice that.

### Memory placement
- **The geoid grid:** `geoid_grid.c` (2749 lines, a large `const` table) must be `PROGMEM`, or it fills RAM1. A `CORE_ROM` macro in the port layer (empty on the Pico, `PROGMEM` on the Teensy) marks every large `const` table in the shared core. The same goes for INSLIB's world magnetic model table (`magnetic_model.h`, used by `imu_calib.c` and `nav_core1.c`): it is in the INSLIB fork, so either the fork gets the same kind of macro (a one-line change on branch `body-vel`, carried on rebases) or the table's RAM cost is accepted after measuring it (phase 3). Web pages and `common.js` / `css` likewise. The geoid grid only matters in Sweden; on the Teensy it can also be left out by a build flag (proposal: kept, it costs flash only).
- **Cold code to `FLASHMEM`:** the setup code, the calibration solvers (`imu_calib_*`, run seldom, about once a second at most), the web handlers and the JSON writer can run from flash through the cache. The filter, the sensor tick, the parsers and the PPS ISR stay in ITCM (the default).
- **Budget check:** after each build, read the `.map` (New Dawn already writes `firmware.map`) for ITCM, DTCM and free stack. Write a small script, `firmware/tools/teensy_mem.py`, which prints those and fails under 32 KB of free stack (INSLIB needs about 13 KB, `plans/inslib-nav-suite.md`; New Dawn's own needs are unknown).
- **The inverse of `check_ram_path.py`:** nothing reachable from the PPS ISR, the sensor tick or the filter interrupt may be in `FLASHMEM` (it would stall during a flash write and be slow on a cache miss). Extend `check_ram_path.py` with a Teensy mode that reads `firmware.elf`'s disassembly and lists such calls.

### Optimisation
- New Dawn builds with `-Os` for everything. INSLIB and the filter path are built with our library's own build flags (PlatformIO `library.json` `build.flags`): on the Pico INSLIB is `-O2` and the rest of the core 1 path `-O3`.
- The double-precision FPU means INSLIB's `double` maths runs in hardware. The RP2350 uses its double co-processor.
- Expected `nav_suite_update()` time: 60–100 µs mean, about 0.4 ms worst. That is the Pico's 256–284 µs / 1.6 ms scaled by clock and FPU (estimate, measure in phase 3).
- At 800 Hz that is 5–8 % of the CPU (estimate).

## Code layout

### In this repo
| Path | What | Built by |
|---|---|---|
| `firmware/core/` | the platform-free modules moved out of `firmware/app/` and the driver parsers: `aog_pgn`, `clock_sync`, `flow_nav`, `front_imu`, `front_link`, `geoid` (+ grid), `ground_point`, `imu_calib_*` (the solvers; `imu_calib.c`'s glue is in phase 0's port work), `lidar_range`, `nmea_out`, `nmea_fmt.h`, `paogi`, `pole_aid`, `pole_mount_fit`, `rtcm_frame`, `rtcm_src`, `speed_ppm`, `web/jsonw`, `web/config_web` (it already talks only to the `web.h` API), the new `ins_glue` (above), and from the drivers `ubx`, `rtcm_msm`, plus the UM98x binary parser and the EasyProfile codec, extracted in Phase 0 into `core/drivers/um980/um980_bin.c` and `core/drivers/tm210/tm210_ep.c` (the PPS interrupt moved to `port/pico/port_pps.c`) | Pico CMake, the host tests, PlatformIO |
| `firmware/core/port/` | the port layer's headers. Built in Phase 0: `port.h` (`port_time_us()`, `port_irq_save()` / `port_irq_restore()`, `CORE_ROM` / `CORE_COLD` / `CORE_NOINIT`; each platform's `port_impl.h`), `port_pps.h` (the PPS edge counter) and `flash_rec.h` (records by id); the `uart_dma` API stays the Pico driver's `uart_dma.h`. Proposed for the Teensy, not written: GPIO edge capture, a queue with a lock, a log hook | — |
| `firmware/port/pico/` | the Pico back ends (`port_impl.h`, `port_pps.c`, `flash_rec.c`; `uart_dma` stays in `firmware/drivers/uart_dma`); `web.c` stays the Pico's back end of `web.h` (lwIP httpd, mDNS) | Pico CMake |
| `firmware/port/teensy/` | the Teensy back ends, C++ / Arduino (`DMAChannel`, GPT, `attachInterrupt`, LittleFS, `BASEPRI`) | PlatformIO |
| `firmware/app/` | stays the Pico application (`main.c`, `nav_core1.c`, `eth.c`, `web/`, `bt/`) | Pico CMake |
| `firmware/teensy/` | the Teensy application glue: `ins_aio.cpp` (start-up, the sensor tick, the filter interrupt, the scheduler tasks), `nav_isr.c` (`nav_core1.c`'s loop body as a function called from the filter interrupt), `board_teensy.h` (pins, ports, IRQ numbers, priorities; the Teensy's `board_pins.h`), `web_ins.cpp` (the Teensy back end of `web.h` on New Dawn's `SimpleWebManager`: `web_set_doc()`, `web_set_post_handler()`, `web_locked()`, `web_json_scratch()`; serves our pages), `library.json` | PlatformIO, as a library |
| `firmware/teensy/bench/` | a PlatformIO project of its own: our INS alone on a bare Teensy 4.1 (TM171, a receiver, PPS, USB status text), for bring-up before the merge | PlatformIO |

- **`nav_core1.c` split:** its loop body (pop, build the epoch, `nav_suite_update()`, publish) moves to `firmware/core/nav_filter.c`. As written in Phase 0: `nav_filter_start()`, `nav_filter_set()`, `nav_filter_imu()`, `nav_filter_idle()` and `nav_filter_output()`, with the queues passed in as `nav_filter_io_t`. The Pico's core 1 loop calls them, and the Teensy's filter interrupt will too. The Pico keeps it in SRAM through `firmware/link/default_text_excludes.incl` (no attribute in the source); code the Teensy may leave in flash carries `CORE_COLD` instead (empty on the Pico), since the Teensy runs from RAM by default.
- **`main.c`:** stays Pico-only. The Teensy gets its own, much smaller, glue in `ins_aio.cpp`, which calls the same core modules. Logic that `main.c` holds today and both need (for example the position choice, now `position_best()` in `core/position.c`, `imu_source_poll()`, the 10 Hz `$PAOGI` fill) moves to `firmware/core/` first, as functions taking their inputs as arguments (done in Phase 0).
- **Driver state machines:** `tm210.c`, `um980.c` / `um980_cfg.c`, `ublox_f9p.c` and `gnss_rx.c` use the time and the UART only through the port layer after phase 0, and move to `firmware/core/drivers/`. `pulse_in`, `flow_io`, `bmp581` (I2C), `tfluna`, `w5500` and `ap_servers` stay Pico-only for now.
- **The EasyProfile driver:** `tm210` becomes `easyprofile` with a model profile (TM210, TM171): Setting layout guard, the raw packet, the RPY length (16 bytes on the TM171), the rates and bauds, and the noise figures. `pi/flow/src/tm171.cpp` (C++, host-tested on a real TM171) is the reference for the TM171's details; port the facts, keep the C driver. Plan: [imu-tm210-config.md](imu-tm210-config.md), which gets a "TM171 as the main IMU" section.
- **Language:** the shared core stays C11 with `extern "C"` guards in its headers. The Teensy glue is C++ in the Arduino style (`setup()`-time init, Paul's classes), with no exceptions and no RTTI, as New Dawn builds.
- **Host tests:** unchanged in `firmware/tools/test_*.c`. Their include paths move to `firmware/core/`. `test_nav_filter.c` was added in Phase 0; `test_port_queue.c` (the Teensy queue's logic with a mocked lock) comes with the Teensy queue.

### In the New Dawn fork
- **Where it lives:** a public fork of `AgOpenGPS-Official/Firmware_Teensy_AiO_26` under the user's GitHub account, nothing offered upstream (decided).
- **Our code** comes in as a git submodule at `lib/opengins/`. It points to the public OpenGINS repo, because this repo is private and can't be a submodule of a public fork. Its `library.json` (at the repo root, or `firmware/teensy/library.json` with `srcDir` / `srcFilter`) names the sources: `firmware/core/**`, `firmware/port/teensy/**`, `firmware/teensy/**` minus `bench/`, and `external/INSLIB/src/**` (the INSLIB fork, itself a submodule, so the fork clones with `--recursive`).
- The development loop before an export: point the submodule at a local clone of this repo with `pio` and `lib_extra_dirs`, or a `symlink://` dependency (PlatformIO supports both).
- **New `[env:aio45]`** in `platformio.ini` beside `[env:teensy41]`: `-DAIO_BOARD_V45 -DAIO_INS_OPENGINS`, `-DUSB_TRIPLE_SERIAL` if New Dawn doesn't already set its USB type, and the platform pinned to the version New Dawn last built with (6.0.0). **Pin the platform version** in both envs so a Teensy platform update doesn't change the build under us.
- **Edits to New Dawn's code** (each behind `AIO_INS_OPENGINS` or `AIO_BOARD_V45`, kept small, upstream-friendly):
  1. **Board profile v4.5:** `HardwareManager.h` and `SerialManager.cpp` get the v4.5 pins and the serial map (GPS1 Serial7, IMU Serial5, radio Serial3, GPS2 Serial2) and, if the board needs it, the ADS1115 WAS. The ADS1115 reader is in the v4.5 firmware's `zADS1115.*` (GPL-3.0). This is New Dawn work, independent of the INS; it stays in the fork.
  2. **Serial ownership:** with `AIO_INS_OPENGINS`, `SerialManager` doesn't open GPS1 and the IMU port, and the scheduler doesn't register `taskGPS1Serial` or the IMU task. `GNSSProcessor` and `IMUProcessor` stay linked for the GPS2 / dual-F9P paths, fed nothing from those ports.
  3. **Navigation output:**
     - `NAVProcessor` gets a source switch.
     - With our INS running, its UDP output is our `$PAOGI` (`paogi_fill()` and the formatter from `firmware/core/paogi.c`, the ground point included) at 10 Hz from our scheduler task, through New Dawn's `sendUDPbytes()` to port 9999.
     - `$PANDA` and New Dawn's own `$PAOGI` builder are not used.
     - While our filter is down, `position_best()` (`firmware/core/position.c`) already outputs the receiver's position (as on the Pico), so the switch doesn't have to fall back to New Dawn's GNSS path.
  4. **RTCM:** `RTCMProcessor` (UDP 2233 and the radio on Serial3) hands each datagram or radio chunk to our `rtcm_frame.c` → `rtcm_src.c` → `gnss_rx_send_rtcm()` instead of writing the GNSS UART itself. The source arbiter gets a new source `radio`. Only one writer ever touches the receiver's COM1, as the Pico requires.
  5. **Virtual WAS** (`WheelAngleFusion`): reads the GNSS and IMU processors. With our INS, feed it from `nav_output_t` (yaw rate, speed, heading) through a small adapter, or keep it off in the first release (proposal: off at first, adapter in phase 6).
  6. **Web:** see "Web pages and settings" below.
  7. **Status:** New Dawn's 1 Hz status log and its `/ws` telemetry get an INS line (mode, fix, satellites, heading source, IMU rate, queue drops).
- **Upstream sync:** the edits stay behind the two flags so `git merge upstream/main` stays mostly conflict-free. Record the upstream commit each merge is based on in the fork's `README.md`.

## Web pages and settings
- **Network settings:** New Dawn owns the IP, subnet and its web server; our `eth_*` and Wi-Fi settings fields are ignored on the Teensy (kept in the struct for the shared format).
- **Our pages:** `status.html`, `config.html` and `calib.html` from `firmware/app/web/www/` are served by New Dawn's `SimpleWebManager` under `/ins/` (`/ins/status.html` …), as `PROGMEM` strings generated at build time. A PlatformIO `extra_scripts` step turns `www/` into a header, like the Pico's build does.
  - Same JSON endpoints under `/ins/`: `status.json`, `config.json`, POST `config`, and the calibration commands.
  - Written by `jsonw.c` and `config_web.c` unchanged: `config_web.c` already goes only through `web.h` (`firmware/core/web/config_web.c`), so the Teensy needs a back end of `web.h` (`web_ins.cpp`), not a change to `config_web.c`. The lwIP parts are all in `web.c`.
  - New Dawn's home page gets a link to `/ins/status.html`.
- **Page contents:** the Teensy hides the pole, rodless, Bluetooth, Wi-Fi, NMEA-on-USB, W5500 and "Ethernet fitted" settings. `config.html` already hides fields per platform; add a `board` field to `/config.json` so the page hides what the Teensy doesn't have.
- **Blocking:** New Dawn's web server can block the loop (issue #46). Our handlers must not add to it: `/ins/status.json` is assembled in three passes as on the Pico (`main.c`, "three loop passes") or served from a buffer built at 1 Hz.
- **Settings storage:**
  - Our records (settings, IMU calibration, the magnetometer set, pole mount unused) go into **New Dawn's LittleFS** as one file per record (`/ins/settings.rec`, `/ins/imucal.rec` …), through the Teensy back end of `core/port/flash_rec.h`. Same header, magic, version and CRC as `flash_rec.c`, so `settings_load()`'s migration by size works unchanged.
  - The EEPROM range 700–1199 "INS config" stays New Dawn's (it is too small for our records and is theirs).
  - **Check** where New Dawn's `LittleFS_Program` region sits against FlasherX's OTA buffer (both use free program flash) before adding files.
- **Saves:** the calibration saves by itself in the background (`imu_calib.c`). On the Teensy a save turns interrupts off for the erase. Keep New Dawn's rule ("don't block the 100 Hz loop for more than 1 ms") in mind: an erase blocks the autosteer loop too. Proposal: defer our background saves while the autosteer is engaged (New Dawn knows `guidanceStatus`), so a save never happens while steering. **Measure** the stall in phase 3.

## The TM171 as the main IMU
- **Profile:** a TM171 is not a TM210. INSLIB needs its noise figures (`acc_psd`, `gyr_psd`, the bias random walks) from an Allan variance on our TM171 (`firmware/tools/tm210_allan_log.py`; still open in [front-camera-unit.md](front-camera-unit.md) step 1). The defaults become per-model in `app_config.h` (`APP_IMU_TM171_*`). The calibration's limits and priors (`imu_calib_*`, `APP_CAL_*`) get a per-model set where they differ (gyro bias range, scale limits).
- **Rate and baud:** raw (CMD 41) plus Status at 800 Hz, or 400 Hz if the port only passes 460800 (above). Provisioned by the driver at boot like the TM210 (RAM, then flash), never a TM171 calibration command.
- **Magnetometer:** the TM171 has one. In the cab, next to the AiO's electronics and the steering motor's wires, it may be unusable. The magnetometer check (`imu_calib_magchk.c`) withholds it by itself when it disagrees with GNSS; with a dual-antenna UM982 it is not needed. Proposal: on by default, as on the Pico, and judged on the first tractor test.
- **Mounting:** the TM171 sits on or near the AiO board in the cab, not on the roof. The lever arm to the antenna (2–3 m, estimate) and the mounting rotation are web settings as today. The AiO box may be mounted at any angle: the mounting rotation must accept any of the 24 axis-aligned orientations, plus the learned residual (`imu_calib_rot.c`).
- **Front unit's TM171** as a backup (`front_imu.c`): still possible over UDP, once the front unit link runs on QNEthernet (phase 6).

## PPS
- **Wiring** (decided): the receiver module's PPS pad to a free Teensy pin. The module's PPS must be 3.3 V (to check on the UM982 and F9P modules as fitted on the AiO; [gnss-um98x-config.md](gnss-um98x-config.md) already lists the check).
- **Source:** the simpleRTK2B's `TPS` pin (3.3 V on the board, [gnss-ublox-f9p.md](gnss-ublox-f9p.md), "Pins at 3.3 V"). The AiO doesn't connect it (the GPS sheet leaves the shield's D3–D7 open), so a wire runs from `TPS` (or its pad) to the Teensy.
- **Pin:** one that the v4 Std board and its firmware leave free (the pin table above):
  - **First choice: pin 33**, if it can be reached on the board. Pin 35 is the alternative.
  - **Else pin 0 or 1**, from Serial1, which the board doesn't use. Then Serial1 can't be used later.
  - Not pin 20: that is TX5, needed for the TM171.
  - Pick on the board in the gate, step 1. The core's `attachInterrupt()` works on any of them.
- **Capture:** an edge interrupt at priority 16 reads `port_time_us()`. At 600 MHz the latency is well under 1 µs (estimate). GPT input capture would remove the latency entirely but only exists on a few pins; not needed for the Pico's timing model.
- **Without PPS** (wire missing or broken): the drivers already time GNSS epochs by arrival when no PPS edge has come. The status page shows "PPS: none". No new fallback is built (decided: wire the PPS).

## Phases
Each phase ends with something tested. No phase changes how the Pico firmware behaves.

### Gate before phase 1: can the v4.5 board run New Dawn?
Phase 0 (done) was worth it for the Pico alone; the Teensy phases only pay off if the merge target works. So the two board checks come first (builder's call):
1. On the bench board, check the pin table above (from the V4.1 / V4.2 Std schematic; no v4.5 schematic is at hand):
   - the IMU socket's supply against the TM171;
   - add the TX5 wire (pin 20) to the TM171's RXD;
   - the simpleRTK2B's `TPS`, and the PPS wire to pin 33 (or 35, 0, 1).
2. Stock New Dawn on the v4.5 on the bench, with a first board profile (edit 1) and no INS: WAS reading, PWM output, switches, Keya if fitted, `$PANDA` to AgOpenGPS.

If step 2 fails or needs more than a board profile, stop and decide with the user before phase 0 (decided, "Answers from the user" 3).

### Phase 0: shared core, in this repo (Pico only)
1. Create `firmware/core/` and `firmware/core/port/`. Move the platform-free modules (table above) with `git mv` so history follows.
2. Write the port headers and the Pico back ends (thin wrappers over today's calls).
3. Extract the UM98x binary parser from `um980.c` and the EasyProfile codec from `tm210.c` into files of their own (no SDK calls; host tests for both, from frames captured on the bench). Then route the drivers' `time_us_64()`, UART, GPIO and flash calls through the port layer: `tm210`, `um980`, `um980_cfg`, `ublox_f9p`, `gnss_rx`, `imu_calib` (glue), `settings`, `flash_rec`, `pole_mount`, `field_io`, `usb_log` (its record writer only).
4. Split `nav_core1.c` into `firmware/core/nav_filter.c` plus the Pico's core 1 loop.
5. Move `best_position()` (now `position_best()` in `core/position.c`), `imu_source_poll()`, the `$PAOGI` tick logic and the parser-to-filter glue (`ins_glue.c`, above) out of `main.c` into core functions.
6. Move `config_web.c` and `jsonw.c` to the core; `web.c` stays the Pico's `web.h` back end.
7. Add `CORE_ROM`, `CORE_COLD` and `CORE_NOINIT` (`port.h`; `CORE_COLD` replaced the planned `CORE_HOT`, see the `nav_core1.c` split above).
8. Update `firmware/MODULES.md` (module list), `firmware/CLAUDE.md` (the core / port / app split), the root `CLAUDE.md` ("Firmware rules"), `BUILDING.md` (test include paths), `firmware/CMakeLists.txt`.

**Written 2026-12-06** (plan `docs/superpowers/plans/2026-12-06-teensy-phase0-shared-core.md`): steps 1–8, except the `$PAOGI` tick logic in step 5, which stays in `main.c` for now (its rules are already in `paogi.c`). Host tests pass, both boards build, `check_ram_path.py` is clean.

**Bench check 2026-12-06** (the Pico 2 W on flow with the TM210, the BMP581 and the UM982 single antenna, RTCM from the base over USB, SWD flashing without erasing the records; 10 min each, `/status.json` at 5, 7.5 and 10 min):

| | baseline `c81128e` | Phase 0 `73099be` |
|---|---|---|
| Settings record / calibration record | seq 59 from flash / record 793–794 | seq 59 from flash / record 795–796 (read, then saved on as usual) |
| INS | FULL, RTK fixed, 1 reinit | FULL, RTK fixed, 1 reinit |
| `pps_edges` | 316 / 466 / 611 (1 Hz) | 316 / 466 / 611 (1 Hz) |
| Core 1 load | 9.5–9.9 % | 9.7 % |
| `update_us` mean / max | 114–118 / 544–560 | 115–117 / 543–553 |
| Queue drops | none | none |
| `/status.json` keys | | identical |
| **Core 0 load** | **17.8–18.0 %** | **21.6–22.2 %** |
| Core 0 idle pass, min / mean | 12.4 / 19.0 us | 18.6 / 24.5 us |

Everything matches except core 0's load, about 4 points higher (the gate was ±1 %). The work passes are the same (930–937 a second); the empty pass of the main loop got slower. Short runs per commit (150 s): `c81128e` 17.9 %, `b47538d` (port layer) 20.2 %, `1a979f4` (framers, flash records) 21.0 %, Phase 0 22 %. Not the layout as such: 2 KB of padding in the baseline and 4 KB in Phase 0 moved neither. A PC-sampling profile over SWD (3000 samples each) shows no new hot spot: the extra time is spread over the polling calls and small getters core 0 runs from flash, so it looks like more XIP cache misses from the code spread over more files, not new work. Core 1, the filter, is unchanged.

**XIP cache counters, 2026-12-07** (Pico 2 W on flow, same bench inputs, RTCM from the base; `XIP_CTRL` CTR_HIT / CTR_ACC at `0x400c800c` / `0x400c8010` cleared and read over SWD around a 60 s window, 3 windows per build; the counters count every flash fetch, core 0 and DMA alike, and are 32-bit so they ended near 4.2 G, short of saturating):

| | baseline `c81128e` | Phase 0 `73099be` |
|---|---|---|
| Flash accesses per 60 s | 4.04–4.19 G | 3.20–3.25 G |
| Hit rate | 98.0–98.2 % | 96.8 % |
| Misses per 60 s | 77–80 M | 103–104 M |
| Core 0 idle pass, min | 12.1–12.5 us | 18.4–19.4 us |

Phase 0 fetches about 20 % fewer words from flash (more time spent per fetch, fewer idle passes: 40–48 k a second against 32–34 k) yet misses about 33 % more, +0.4 M a second. At a rough 30–40 cycles per refill (an estimate, not measured) that is 12–17 M of core 0's 266 M cycles a second, 4–6 points, which fits the 4 points. So the extra load is XIP cache misses. The `/status.json` load figure itself moves a lot between 5 s windows (9.6 to 22 % on the same build), so it was not used here. **SRAM test, 2026-12-07** (same bench; `default_text_excludes.incl` extended with core 0's polled files: `gnss_rx`, `imu_source`, `field_io`, `usb_log`, `eth`, `front_link`, `paogi`, `pole_mount`, `position`, `ins_glue`, `clock_sync`, `rtcm_frame`, `rtcm_src`, `flow_nav`, `front_imu`, `lidar_range`, `nmea_out`, the `tm210`, `um980` and `ublox_f9p` drivers, `uart_dma`, `bmp581`, `tfluna`, `pulse_in`, `flow_io`; about 45 KB; `main.c` and `imu_calib.c` left in flash):

| | Phase 0 `73099be` | same, polled files in SRAM |
|---|---|---|
| Hit rate | 96.8 % | 98.3 % |
| Misses per 60 s | 103–104 M | 67 M |
| Core 0 load (status.json) | 22 % | 13.5–13.7 % |
| Core 0 idle pass, min / mean | 18.4–19.4 / 24–25 us | 12.2–12.5 / 16.1–16.5 us |

The misses fall below the baseline's (77–80 M) and the load below its 18 %, so the extra load was flash fetches. The cost is heap: a first try with `main.c` as well (about 91 KB moved) left 3.7 KB of heap and panicked in `check_alloc` at boot (the stock build has 94 KB of heap; this one about 32 KB). Not kept as a change. The heap peaks at 11.9 KB (the `mem` figures, `7386d04`), so this set would still fit with about 20 KB to spare, but the optimisation level below did better without it.

**Optimisation level, 2026-12-07** (same bench, 2 min after each SWD flash, three 40 s windows of `/status.json` every 5 s and the XIP counters, scaled to 60 s; core 0's own sources only, through `APP_CORE0_OPT` in `firmware/CMakeLists.txt`; the core 1 path, the ISR drivers and the SDK stay `-O3`):

| core 0 sources at | `-O3` (`7386d04`) | `-Os` (`58de4c7`) | `-O2` (`3b75b8b`) |
|---|---|---|---|
| Polled flash code | 172 KB | 123 KB | 141 KB |
| Core 0 load | 19.7–21.3 % | 35.4–41.9 % | 15.3–16.1 % |
| Hit rate / misses per 60 s | 98.0 % / 80 M | 96.9 % / 97 M | 97.6 % / 89 M |
| Core 0 idle pass, min / mean | 12.9–14.1 / 18.3–19.2 us | 14.9–15.9 / 19.5–19.7 us | 15.9–16.9 / 21.1–22.9 us |
| Core 0 longest pass | 2.4–2.9 ms | | 1.9 ms |
| Core 1 load, `update_us` mean / max | 9.7 %, 116 / 546 | 9.9 %, 118 / 547 | 9.6 %, 113 / 552 |

INS FULL, no queue drops or ring overflows in each. `-O2` is the default since `3b75b8b`, below the pre-Phase 0 baseline's 18 %. It misses the cache more than `-O3` and still loads core 0 less, so the misses are not the whole story: `-O3`'s larger, unrolled per-sample code costs more than the misses it saves, and `-Os`'s slower code far more. The `-O3` figure the same day (20 %, 98.0 % hits) is lower than 2026-12-06's 22 % (96.8 %) on `73099be`; not investigated.

**Done when:** every host test passes; `pico2_w` and `pico2` both build; `check_ram_path.py` reports nothing; a Pico on the bench gives the same status figures as before the refactor (INSLIB FULL with the receiver, same CPU load ± 1 %, same `update_us`). One commit per step, so a regression is easy to bisect.

### Phase 1: Teensy bench project (no New Dawn yet)
1. `firmware/teensy/bench/platformio.ini`: Teensy 4.1, the platform pinned, `USB_TRIPLE_SERIAL`, `-O2` for our code.
2. Teensy port back ends: `port_impl.h` (`port_time_us()` on GPT2, `port_irq_save()` / `port_irq_restore()` with `BASEPRI`), a queue, a log hook (USB serial 2), `port_pps.c` (the PPS pin), `flash_rec` on LittleFS.
3. `port_uart` on LPUART + `DMAChannel`, first with a loopback test (TX to RX on one port at 921600 for 10 minutes: byte count, no loss).
4. The sensor tick and the filter interrupt; `ins_aio.cpp` with a `loop()` of its own.
5. USB status text (the Pico's text status lines that apply).

**Done when:** on a bare Teensy 4.1 with the TM171 on Serial5 and a UM980 / UM982 / F9P on Serial7 and PPS wired, the filter reaches FULL with RTK; no queue drops in 30 minutes; `update_us` mean and max printed; the PPS interval spread printed.

### Phase 2: the TM171 as the main IMU
1. `easyprofile` driver with the TM171 profile (from `pi/flow/src/tm171.cpp`'s facts). Host test with the TM171 packets from `pi/flow/tests/test_tm171.cpp`.
2. Allan variance of our TM171 (`tm210_allan_log.py` through the bench project's USB log, 3 h static). Noise figures to `APP_IMU_TM171_*`.
3. Calibration limits per model.
4. On the Pico too: the driver is shared, so a TM171 on the Pico's UART0 works as well (free test bed).

**Done when:** the INS runs FULL on the TM171 on the bench Teensy and on the Pico; the calibration learns the gyro bias at standstill; `inslib_replay` on a TM171 log gives a solution comparable to the TM210's on the same drive (field log, phase 5).

### Phase 3: timing and memory on the Teensy
1. CPU load per context with `ARM_DWT_CYCCNT` (cycles in the sensor tick, the filter interrupt, and thread mode by subtraction). A Teensy variant of `cpu_load.h`.
2. The longest interrupts-off window during a LittleFS file save and during an EEPROM write (toggle a pin around it, or the cycle counter across the save).
3. `teensy_mem.py` and the Teensy mode of `check_ram_path.py`.
4. Size the DMA rings and the IMU queue from item 2.

**Done when:** the figures are in this plan, replacing the estimates, and no drops are seen through 20 saves in a row.

### Phase 4: merge into New Dawn
1. The v4.5 pin table and the board profile come from the gate above.
2. Fork, `[env:aio45]`, the submodule, the platform pin.
3. The v4.5 board profile from the gate, tidied into edit 1.
4. Edits 2–4 and 7: serial ownership, `$PAOGI`, RTCM, status.
5. Our scheduler tasks registered in New Dawn's `setup()`: the 10 Hz `$PAOGI`, the 1 Hz status, the calibration, the settings, at the rates the Pico runs them.
6. Web pages under `/ins/`, the LittleFS records.
7. Grep for `IntervalTimer`, NVIC priorities and `__disable_irq` in New Dawn's `lib/` and note every one; check that none masks our tick for long.

**Done when:** on the AiO v4.5 on the bench, AgOpenGPS / AgOpenWeb shows our `$PAOGI` (position, heading, roll) at 10 Hz on UDP 9999; RTCM from AgOpenWeb reaches the receiver (RTK fixed); the autosteer steers the motor from PGN 254 as before; New Dawn's web pages and ours both work; the INS keeps running while a large web page loads (`n_stall_epochs` doesn't rise).

### Phase 5: tractor tests
The tests in [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md) (sign conventions against AgOpenWeb's display, "Testing") and [inslib-nav-suite.md](inslib-nav-suite.md) (standstill test 6), now on the AiO:
1. Static: heading and roll steady while parked for 10 minutes.
2. Driving lines with RTK: cross-track against a straight AB line, compared with New Dawn's own `$PANDA` output on the same receiver (same day, same field).
3. RTK loss (antenna covered for 10 s): the dead-reckoning hold and the recovery.
4. Autosteer engaged for 30 minutes: no loop overruns in New Dawn's timing stats (`SCHEDULER_TIMING_STATS`), no INS drops.
5. A field log through USB serial 2 (`usb_log.c`'s format, `field_log.py`) for the replay.

### Phase 6: options
In order, each a step of its own:
1. The front camera unit over QNEthernet: `front_link.c` on a QNEthernet UDP socket on port 5800 (beacon, settings, clock sync), the flow velocity and the TM171 backup batches. Needs a small `eth_udp` port header (the Pico's `eth.c` channel layer, generalised).
2. Virtual WAS fed from the INS (edit 5).
3. Wheel speed pulses on a free input pin (`pulse_in` on Teensy GPIO interrupts), once the Pico's wheel-speed fusion is done ([wheel-odometry-aiding.md](wheel-odometry-aiding.md)).
4. A watchdog for the merged firmware (New Dawn issue #46), with the INS's own health (filter interrupt ran in the last 50 ms) as one of its conditions.
5. NTRIP client on the Teensy ([ntrip-client.md](ntrip-client.md)) through QNEthernet's TCP client, if AgOpenWeb's client isn't enough.

## Not carried to the Teensy
The barometer (decided 2026-12-06: the AiO has none, and none is added): `use_baro` is always off on the Teensy, so the filter takes its height from GNSS only (`height_src` = `gnss`, the setting the Pico already uses with RTK), and `config.html` hides the barometer and height-source settings there. `bmp581` stays Pico-only.

Pole aiding, the rodless pole, the pole mount, Bluetooth NUS, Wi-Fi station and AP, `nmea_out` on USB, the W5500 driver and `eth_netif.c`, the optical-flow trigger and strobe (`flow_io`: the PIO UART link is replaced by the front unit over UDP), `die_temp.c` (the i.MX RT has its own temperature monitor; `tempmonGetTemp()` in the core can replace it later), `reset_reason.c` (the i.MX RT's SRC reset status can replace it later). The modules stay in the shared core where they are platform-free; the Teensy library's `srcFilter` leaves them out.

## Risks
| Risk | Effect | What reduces it |
|---|---|---|
| New Dawn doesn't run on the v4.5 board without real work | the merge target isn't usable | the gate before phase 1; the board profile can go upstream |
| RAM1 too small for New Dawn + INSLIB + our modules | build fails or the stack overflows | `FLASHMEM` for cold code, `PROGMEM` tables, `teensy_mem.py` from phase 1; PSRAM is not an option for code |
| Flash erase stalls with interrupts off | lost PPS edge, the filter late, the autosteer late | DMA rings sized from the measurement; saves deferred while steering |
| IMU port on the v4.5 can't pass 921600 | lower IMU rate | 400 Hz at 460800; INSLIB runs at the IMU's rate |
| TM171 noise worse than the TM210 | worse dead reckoning | its own noise figures; the dual-antenna UM982 for heading |
| New Dawn upstream churn | merge conflicts | edits behind two flags; upstream commit recorded per merge |
| An `IntervalTimer` in a New Dawn library | its ISR runs at our tick's priority | grep in phase 4; GPT1 for the tick instead |
| QNEthernet called from an ISR by mistake | random crashes | rule in `firmware/teensy/README.md`; all network calls in thread mode only |
| PPS level 5 V on the fitted module | Teensy pin damage (3.3 V only, not 5 V tolerant) | measure before wiring |

## Answers from the user (2026-12-06)
1. **Your own AiO board only** (decided). So: no PPS-less timing mode beyond what the drivers already do, no "restore stock TM171 settings" button, no BNO085 or "no INS" fallback. The TM171 is provisioned for raw output and stays that way.
2. **A public fork of New Dawn under the user's GitHub account, nothing offered upstream** (decided). The INS comes from the public OpenGINS export as a submodule. The New Dawn edits still stay behind `AIO_BOARD_V45` / `AIO_INS_OPENGINS`, only to keep `git merge upstream/main` easy; they need not be upstream-ready.
3. **If New Dawn can't run on the v4.5:** stop at the gate and decide then, with the results in hand (decided).
4. **The bench board is an AiO v4.5 Standard with a u-blox ZED-F9P** (decided). Consequences:
   - single antenna: the heading comes from the course over ground (INSLIB `automotive_mode`, tractor) and the magnetometer, no dual-antenna heading; the TM171's quality matters more for heading at standstill and slow speed (phase 5 test 1);
   - the F9P path is `ublox_f9p.c` through `gnss_rx.c` ([gnss-ublox-f9p.md](gnss-ublox-f9p.md)); its open items (UART1 at full rate, the time pulse, outdoor sigmas) are now on this plan's path too;
   - the PPS is the simpleRTK2B's `TPS`, not connected on the AiO: a wire to pin 33 (PPS section). The driver already sets the time pulse at 1 Hz, 100 ms, rising ([gnss-ublox-f9p.md](gnss-ublox-f9p.md));
   - the UM98x drivers stay in the build (detected at boot as on the Pico), untested on the Teensy.

## Still to do before code
- The gate before phase 1: check the pin table on the bench board (the IMU supply, the TX5 and PPS wires), and stock New Dawn with a v4 Std board profile settles whether the merge target works.
