# GNSS: UM98x (UM980 / UM982) auto-configuration and antenna mode

## Context
The user should only have to connect a receiver, new or previously used, and the Pico configures it. No PC tool and no manual steps. The receiver is a Unicore UM980 (one antenna) or a UM982 (two antennas, GNSS heading). Both run the same N4 firmware family and command set, have the same three UARTs and come on ready-made modules with the same connections, so one plan covers both. This plan covers the command set, the antenna-mode setting, the boot-time state machine that detects, checks and provisions the receiver, how commands and RTCM share the one port, and how the dual-antenna heading feeds INSLIB.

A single antenna gives only course over ground as a GNSS heading source (`automotive_mode`, [inslib-nav-suite.md](inslib-nav-suite.md)), and course over ground has three problems:
- It is undefined at standstill and below the minimum speed (2 m/s by default).
- It is wrong by 180° when reversing. INSLIB down-weights short reversing, but sustained reversing still drags yaw (comment on `ins_fuse_gnss_course_yaw()` in `external/INSLIB/src/ins.c`).
- After power-on, yaw stays unknown until the tractor drives forward.

A UM982 with both antennas outputs the heading of the ANT1 → ANT2 baseline. That is a real heading, valid at standstill and when reversing.

Decisions fixed by the user:
- **Antenna mode is a setting**, `single` or `dual`. It has a compile-time default, and the web config page can override it. A build whose default is single (UM980) can be switched to a UM982 with dual antennas. A change takes effect after a reboot. See "Antenna mode" below.
- **A UM982 with the slave antenna disabled is treated as a UM980**: the same logs and course-over-ground yaw, only with the UM982's lower maximum output rate. Its signal group in single mode was meant to be `CONFIG SIGNALGROUP 2 0`, but the UM982 refuses it (bench results 2026-11-12). The target table's fallback applies: keep `3 6`, so the slave antenna still tracks, and leave the heading unused.
- The sequence starts with `FRESET`, then a 15 s wait for the reboot, then `CONFIG SIGNALGROUP` (all constellations), then a wait for that reboot, and it ends with `SAVECONFIG`.
- COM1, COM2 and COM3 all run at **460800**.
- **No port is ever locked** (`CONFIG RXTYPE` is never sent), because of the risk of bricking the receiver.
- **The Pico uses only one receiver port**, the one its UART1 is wired to, found at boot since 2026-12-25 (COM1 on the first module, COM3 on the second module's 6-pin connector). Where this plan says COM1 for the Pico's port, read that port. It carries commands, binary logs out and RTCM corrections in. The module's USB-C port (COM3 on the first module, COM1 on the second) is left free for a PC running UPrecise. Receiver firmware upgrades are done that way and are out of scope for the firmware. The COM2 pins are not connected. Only their baud rate is set.
  - **Exception, Zero 2 W companion only** ([pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)): COM2 is wired both ways to the Zero's UART. The Zero writes only CRC-checked RTCM into COM2 RX and never sends commands, so the Pico stays the only device that configures the receiver (a PC in a `gnss_tcp` session reaches COM1 only through the Pico, which re-checks the config afterwards). COM2 TX carries `GPRMC COM2 1` and `GPZDA COM2 1`, which the Pico enables after the `UNLOG`s, for the Zero's NTP server. Whether the Zero is fitted is a compile-time choice: the Zero-companion firmware is its own build (plain Pico 2, TinyUSB instead of BTstack), and only that build adds the two COM2 logs to the target table and to the fast-path check. RTCM then enters COM2, not COM1. COM2 stays `AUTO`; no `RXTYPE` lock.
- **Dual-antenna heading mode is `CONFIG HEADING VARIABLELENGTH`**: the receiver does not hold the baseline length fixed.

Sources:
- `docs/Unicore Reference Commands Manual For N4 High Precision Products_V2_EN_R1.16.pdf` (Oct. 2026). Section numbers below refer to it. Against R1.15 (Jun. 2026, removed from `docs/`; still in git history), nothing this plan uses changed: the UNIHEADING, HWSTATUS, BESTNAV, PSRVELDRPOS and PPS sections and the position-type values read the same. Three log sections moved: STADOP §7.5.96 → §7.5.98, UNIHEADING §7.5.99 → §7.5.101, and UNILOGLIST §7.5.101 → §7.5.103. A second pass (2026-11-13) read §3.4–3.5, §4.9, §4.32, §4.35–4.36, §4.44, §7.5.2, §7.5.82, §7.5.86, §7.5.93 and §8.2–8.4. It corrected the PVTALG defaults and added the items in "More from the manual (R1.16)" below.
- `docs/datasheets/UM980_Datasheet.pdf` and `docs/datasheets/UM980_User Manual_EN_R1.10.pdf` (UM980 hardware manual R1.10, 2026-06). Section and table numbers marked "UM980 HW" refer to the manual.
- `docs/datasheets/um982-user-manual-en-r1-1.pdf` (UM982 hardware manual R1.1, 2022-09). Section and table numbers marked "HW" refer to it.
- `docs/UM982_Product_Brief_En_mail.pdf` (UM982 product brief) and `docs/PRECISION PRODUCTS LIST 2026_En.pdf` (Unicore's 2026 product list). Marketing sheets: used only where they agree with or update the manuals.

Related: [rp2350-feasibility.md](rp2350-feasibility.md) (port layout), [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md) (RTCM source, NMEA out), [inslib-nav-suite.md](inslib-nav-suite.md) (what the logs feed), [web-config-server.md](web-config-server.md) (antenna-mode setting, status and the "Reconfigure GNSS" action), [gnss-mosaic-x5-vs-um980.md](gnss-mosaic-x5-vs-um980.md) (alternative receiver).

## Receivers
| | UM980 | UM982 |
|---|---|---|
| `VERSIONB` product type (§7.5.2) | 18 | 17 |
| Minimum build (`MODE ROVER`, §3.4) | 7923 | 7650 |
| Antennas | 1 | 2: ANT1 (master), ANT2 (slave) |
| Signal groups (§4.48) | 1, 2, 8, 10; one parameter only | two parameters (master, slave): `4 5` (default), `3 6`, `5 0`, `7 0`. Our build 18975 accepts exactly these (bench results 2026-11-12) |
| Max output rate | 50 Hz on SG 8 only (UM980 HW Table 1-1: "supports 50 Hz in specific mode"); 20 Hz standard. On SG 2, `BESTNAVB COM3 0.05` gives 20 Hz and `0.02` is refused; on SG 8, `0.02` gives 50 Hz (bench results 2026-11-12) | 20 Hz RTK + heading (HW Table 1-1, product brief); no 50 Hz option. On `7 0`, `BESTNAVB COM3 0.02` is refused ("Period 0.02 is not supported for this log message") and `0.05` gives 20 Hz (bench results 2026-11-12) |
| GNSS heading | no | yes, on by default (§1.3) |
| Cold start (TTFF) | < 12 s (UM980 HW Table 1-1) | < 30 s (product brief) |
| Power (bare part, 3.3 V) | 145 mA typical, **180 mA maximum**, 480 mW (UM980 HW Table 2-3) | 180 mA typical, **300 mA maximum**, 600 mW (HW Table 2-4) |
| UART logic | LVTTL at VCC (3.0–3.6 V): in high ≥ 0.7 VCC, out high ≥ VCC − 0.45 V at 2 mA (UM980 HW Table 2-4) | LVTTL (product brief) |
| Firmware build | R4.10Build25621, the latest we have and the one our module runs (read 2026-11-12, [as-received config](../docs/receiver-configs/um980-as-received-2026-11-12.md)) | R4.10Build18975, the latest we have and the one our module runs. See "Receiver firmware builds" |

This project uses 20 Hz on both, so the lower maximum rate of the UM982 costs nothing here.

## Antenna mode
- **Default:** `APP_GNSS_ANTENNA_MODE` in `firmware/core/app_config.h`, `single` unless the build says otherwise.
- **Override:** the web config page stores the mode in the flash config struct ([web-config-server.md](web-config-server.md)). "Revert to defaults" returns to the compile-time value.
- **When it applies:** it is read once at boot. A change needs a reboot, like the Wi-Fi settings. This keeps the target table and the filter's `automotive_mode` fixed while running.
- **Effective mode** from the setting and the receiver found at Identify:

| Setting | UM980 fitted | UM982 fitted |
|---|---|---|
| single | UM980 single | UM982 single (slave off) |
| dual | UM980 single; the diagnostics page warns "dual antenna set, UM980 fitted" | UM982 dual |

- **Switching single → dual:** fit the UM982 and ANT2, set `dual` and `baseline_yaw_b` on the web page, reboot. The fast-path check then fails on the signal group, the heading setting and the logs, and the receiver is re-provisioned. Dual → single works the same way. Swapping a UM980 for a UM982 with the setting left at single gives UM982 single, also after one re-provision.
- **Why not detection alone:** a UM982 can be fitted with one antenna, or with ANT2 on something that moves relative to the cab. The user decides whether the baseline is a heading; the firmware only refuses dual on a receiver that can't do it.

## Hardware
- **Ready-made modules, same connections.** Both receivers come on ready-made modules, not bare LGA parts. Each module exposes a USB-C port that is **COM3** (for a PC, through a CH340 bridge), COM1 RX/TX and COM2 RX/TX on pins, PPS, 5 V and GND. The mapping was found on the UM982 module (bench results below) and is assumed for the UM980 module; check it once. The Pico's UART1 goes to the COM1 pins. The wiring is identical for both, so swapping receivers is a plug change, not a board change. The UM982 module adds the ANT2 connector. **Exception:** on the second UM982 module the USB port is COM1 (see "Bench results (2026-12-24, UM982 second module: short test on a PC)"), and its pins carry COM2 and COM3. The driver finds the port by itself; to check a module by hand, send `VERSIONA COM1` / `COM2` / `COM3` over USB.
  - The bare UM982 (48-pin LGA) is not pin-compatible with the bare UM980 (54-pin LGA) (HW Table 1-1, §2.1), but the modules hide that. The pin-level rules in HW §3 (V_BCKP, BIF pull-ups, antenna feed, power-on ramp) are the module maker's job.
  - The modules have no RESET_N pin, so the firmware can't hard-reset a stuck receiver. It uses `RESET` over COM1, and power-cycling the 5 V would need a load switch (open question). If one is added, the bare part needs its supply below 0.4 V for **more than 500 ms** before the next power-on, with a monotonic ramp (UM980 HW §3.3). The module's own regulator and capacitors may stretch that, so measure the off time at the module's 3.3 V rail.
- **Power:** the module takes 5 V. The UM982's 600 mW figure is for 10 Hz PVT + 10 Hz RTK + 10 Hz heading, so at 20 Hz expect more. The module's regulator and the active antennas add to that, so measure the 5 V current of each module (estimate, not yet measured).
- **Logic level:** both bare parts have LVTTL UARTs at their 3.3 V supply (receivers table), which matches the Pico's 3.3 V GPIO. The module can still level-shift or buffer them, so check on the bench that the module's COM1 TX and PPS swing 3.3 V, not 5 V, before wiring them to Pico GPIO.
- **Antennas (dual mode):** ANT1 (master) and ANT2 (slave), both roof-mounted with a clear sky view.
  - A longer baseline gives a more accurate heading. The receiver doesn't fix the length (VARIABLELENGTH), but the mount must still be rigid. See "VARIABLELENGTH and the mount" below.
  - Record the baseline direction in the body frame (`baseline_yaw_b`, ANT1 → ANT2, measured from the body x-axis). Mounted across the cab (left → right), `baseline_yaw_b` is +90°.
  - `gnss_leverarm_b` in `ins_measurements_t` is ANT1's in every mode, because BESTNAV is the master antenna position.
  - ANT2 tracks fewer signals than ANT1. The HW manual (Table 1-1, 2022) lists BDS B1I/B2I/B3I, GPS L1 C/A/L2C, GLONASS L1/L2, Galileo E1/E5b, QZSS L1/L2. The newer product brief lists GPS L1C/A, L2C; BDS B1I, B3I (no B2I); GLONASS G1, G2; Galileo E1, E5b; QZSS L1C/A, L1C/B, L2C. Either way ANT2 has no L5/E5a. That matters for heading only; position comes from ANT1.

## Facts from the manual
- **`FRESET`** clears the saved configuration, ephemerides and position, sets all ports to 115200 and restarts the receiver (§8.1).
- **`CONFIG SIGNALGROUP`** (§4.48):
  - It reboots the receiver only if the value changes, and it saves itself without `SAVECONFIG`. That is why the manual says to send it before the other settings.
  - The first parameter is the master antenna's group, the second the slave's. **`0` disables the slave antenna** (Table 4-60). On a dual-antenna product an omitted second parameter is set to 0. A single-antenna product rejects a second parameter with an error.
  - UM980 SG 2 covers GPS L1C/A L1C L2C L2P L5, BDS B1I B3I B1C B2a B2b, GLO G1 G2 G3, GAL E1 E5a E5b E6, QZSS L1C/A L1C L2C L5 L1S, NavIC L5 and SBAS.
  - On the UM980 only SG 8 is documented for 50 Hz. 20 Hz is a standard output rate (§7, parameter `0.05`). SG 2 delivers it with the target logs, and SG 8 delivers 50 Hz but drops GLONASS (bench results 2026-11-12, UM980 rate tests).
  - Table 4-61 lists only `4 5` (default) and `3 6` in its UM982 row. R1.16 adds a UMD982 row with `4 5`, `3 6`, `5 0` and `7 0`, the same four values our UM982 accepts. With **SG 3 6**, 20 Hz positioning needs build ≥ 10979, and then only "under specific log requests". `2 0`, the user's choice for UM982 single mode, isn't in the table, and the UM982 refuses it. Build 18975 accepts exactly `3 6`, `4 5`, `5 0` and `7 0` (bench results 2026-11-12).
  - Table 4-60 doesn't match what build 18975 tracks on the master in two places (bench results 2026-11-12, sky test): group 7 tracks no Galileo E6, though the table lists it, and group 3 tracks BDS B1C, not B2a, as footnote 6 says for builds before 23575.
  - The manual says an omitted second parameter becomes 0 on a dual-antenna product. On the UM982 that holds only for `5` and `7`, where `x 0` is valid anyway. Every other master-only form gets a grammar error, `4` included. Always send both parameters.
- **RTCM on the command port:**
  - In rover mode the receiver identifies RTCM input by itself (§3.1).
  - The default port type is `RXTYPE AUTO` (§4.3), so COM1 accepts commands and RTCM together. R1.16 lists `CONFIG RXTYPE` for the UM980 as well as the UM982. That changes nothing here: it is still never sent.
  - `FRESET` returns a used receiver that has a locked port to AUTO.
- **Command checksum:** `CONFIG CMDFORMAT` isn't listed for the UM980 (§4.12), but the UM982 lists `CONFIG CMDFORMAT 0` (bench results). Leave it at 0: commands are plain ASCII ending in CRLF.
- **Read-only checks:**
  - `CONFIG` with no argument returns one `$CONFIG,<item>,<command>*cs` line per setting (§4.1).
  - `UNILOGLIST` lists the active logs (§7.5.103).
- **`VERSIONB`** (msg ID 37) gives the product type, firmware build and serial number (§7.5.2). `MODE ROVER SURVEY` needs UM980 build ≥ 7923 or UM982 build ≥ 7650 (§3.4).
- **`SAVECONFIG`** saves the logs (except ONCE logs) and the port settings (§8.3).
- **Doppler position prediction** is on by default (§4.34). When pseudoranges are poor, the receiver then reports a predicted position as a fix with 0 satellites. For INSLIB that is a fake measurement, so turn it off.
- **`HWSTATUS`** (msg ID 218, §7.5.44, Tables 7-101 and 7-102) is the hardware status log. It is listed for the UM980, UM982 and UM981, among others, and supports **1 Hz output only**. The fields after the header are:
  - Field 2: an Int marked **"Reserved"**. Other firmware reads it as the chip temperature in thousandths of a °C (see "Reference: reading the receiver temperature" below), but the manual doesn't say so. The manual's own example has 66807 there.
  - DC09, DC10 and DC18 (float, V): core supplies with normal ranges of 0.85–1.0 V, 0.95–1.1 V and 1.7–1.9 V.
  - Clockflag (1 = ClockDrift valid), ClockDrift (equivalent velocity, m/s), a reserved float.
  - hwFlag (UCHAR): bit 0 oscillator/crystal, bit 1 VCXO/TCXO, bit 2 26/20 MHz, bit 4 internal/external clock, bit 7 check status valid. Then a reserved UCHAR, PLL_LOCK (USHORT) and two reserved UINTs.
- **Command acknowledgement:** the reply is `$command,<cmd>,response: OK*cs`. An error reply is `$command,<cmd>,response: PARSING FAILED GRAMMAR ERROR,<token>*cs`. Both were confirmed on a UM982 and on a UM980 (bench results below). The UM980 test found more error forms, all without `response: OK`, so the firmware's test (a `$command,` line that contains `response: OK` is OK, anything else is an error) covers them.
- **Heading (dual-antenna products):**
  - Heading is on by default (§1.3). It is the angle clockwise from true north to the baseline from the master antenna (ANT1) to the slave antenna (ANT2).
  - **`CONFIG HEADING`** (§4.18): modes `FIXLENGTH` (default), `VARIABLELENGTH`, `STATIC`, `LOWDYNAMIC`, `TRACTOR`. Table 4-20 describes them as follows:
    - `FIXLENGTH`: the ANT1–ANT2 distance is fixed, and the antennas move together or are static.
    - `VARIABLELENGTH`: the relative position and distance of the antennas change dynamically.
    - `STATIC`: both antennas are static.
    - `LOWDYNAMIC`: low-speed carriers such as pile drivers.
    - `TRACTOR`: the distance changes slowly, "similar to the velocity of a tractor".
    - By that wording, a rigid roof bar fits `FIXLENGTH`. `VARIABLELENGTH` stays the decision (user, 2026-11-13); the three are compared on the bench (Verification 9).
    - `MODE HEADING2 TRACTOR` (§3.5, sent by the V4.1 firmware below) is the Heading2 mode between two receivers, not this command.
  - `LENGTH <cm> <tol cm>` sets a fixed baseline; it isn't used here. `RELIABILITY 1..4` sets the heading reliability threshold; the default is 3.
  - **`CONFIG HEADING OFFSET <heading> <pitch>`** (§4.19) adds an offset to the HEADING, GPTHS and HEADING2 outputs. The default is 0.
  - **`CONFIG SMOOTH HEADING <level> [<pitch>]`** (§4.49, epochs 0–100, 0 = off) works on dual-antenna products only. The target sends `CONFIG SMOOTH HEADING 0 0` on the UM982 so heading and pitch smoothing stay off whatever a firmware default does: the filter does its own smoothing, and smoothing adds lag.
  - **`RESET`** (§8.2) has `RTK2` (slave antenna RTK) and `HEADING` options to restart the heading solution.
  - **`UNIHEADINGB`** (message ID 972, §7.5.101) contains the solution status and position type, the baseline length [m], heading 0–360° and pitch ±90°, heading σ and pitch σ [deg], the base station ID and satellite counts. The note under the table: if the receiver's own INS is enabled, `pos type` can be `INS`, and then the heading comes from the INS, not from the antennas.
  - **`HEADINGSTATUSB`** (ID 521, §7.5.43) echoes the `CONFIG HEADING LENGTH` setting. It isn't needed in "Run".
  - `BESTNAV` refers to the master antenna (ANT1); the slave antenna's position is in a separate log, `BESTNAVH` (§7.5.20).
  - Heading accuracy is **0.1° RMS for a 1 m baseline** (HW Table 1-1, and the product brief). It scales roughly with 1/baseline, so a 2 m bar gives about 0.05° (estimate, not yet measured). RTK accuracy is the same as the UM980: 0.8 cm + 1 ppm H, 1.5 cm + 1 ppm V.

## Receiver firmware builds
The latest builds we have are in `docs/firmware/unicore/`, with the original release notes and English translations in its [README](../docs/firmware/unicore/README.md). They come from https://github.com/AlksSAV/gnss-firmware (copied 2026-11-12). Flashing stays out of scope for the Pico firmware: UPrecise on a PC over USB-C (COM3), as in [rp2350-feasibility.md](rp2350-feasibility.md).

- **UM980 R4.10Build25621** (no date): adapts to the new BeiDou PRN numbering and updates the RTK library for it and for the BeiDou-2 retirement; fixes B2b-PPP after the PRN rework; steadier L6 MADOCA-PPP; Unicore-proprietary compact corrections; better high-reliability mode fixing; anti-spoofing detection with warning messages; QZSS L1C/B tracking and L1S (SLAS) positioning.
- **UM982 R4.10Build18975** (2025-04-30): TruePoint ionosphere service (`CONFIG TPIONUSE ENABLE`); QZSS L6 MADOCA-PPP (`CONFIG PPP ENABLE L6MDCPPP`) and its fusion in PPP auto mode; RTK-assisted PPP (cm within 20 s after an RTK fix, holds > 1 min after RTK loss); a configurable PVT reliability threshold; smoother best position when the position type changes; anti-jamming changes on the master antenna; GSV's last field is now the signal ID (NMEA 0183 v4.11 errata).

What this means here:
- **BeiDou PRN rework.** The UM980 notes say builds before 25621 lost B2b-PPP and RTK stability after BeiDou's PRN change. Update every UM980 module to 25621 or later before field use. Build 18975 is the newest UM982 build we have and its notes don't mention the PRN rework, so look for a newer UM982 build with the same fix. Whether 18975 is affected in RTK use is not known (not yet checked). The second UM982 module came with R4.10Build25623 (2026-06-24) (see "Bench results (2026-12-24, UM982 second module: short test on a PC)"); we have neither its release notes nor its image, so whether it includes the fix is not known.
- **Build check at boot.** Identify already reads the build from `VERSIONA` for the diagnostics page. Add a warning (log and diagnostics) when a UM980 reports a build below 25621. Don't refuse the receiver.
- **GSV signal ID** matters now: the receiver's own GSV is passed through to SW Maps for the skyplot (not yet checked how SW Maps reads the last field).
- **Not used:** PPP (B2b, MADOCA), TruePoint and the proprietary correction format. This project uses RTK from NTRIP RTCM. RTK-assisted PPP could bridge RTK outages, but it needs PPP enabled, which the target configuration doesn't do.
- **Diagnostics candidates:** the UM982 PVT reliability threshold (`CONFIG PVT RELIABILITY`), described in "More from the manual (R1.16)" below; it stays out of the target configuration. Anti-spoofing (`CONFIG ANTISPOOF` and the `SPOOFINFO` log) is out of scope for now and may come in a later version; the manual notes and the UM980 bench result are kept for then.

## More from the manual (R1.16)
Read 2026-11-13. None of these items changes the target configuration; they are candidates and facts for later decisions.
- **Anti-spoofing** (out of scope for now, maybe a later version): `CONFIG ANTISPOOF ENABLE|DISABLE` (§4.9, Table 4-10). The default is DISABLE. It is listed for the UM980 and UM982; R1.16 added the UM980.
  - The log is `SPOOFINFO` (msg ID 530, §7.5.93, Table 7-163), 1 Hz, listed for the UM982 only. Fields: a spoofing flag (0/1); SpoofNoticeMask (bit 0 position anomaly, bit 1 time, bit 2 tracked satellites, bit 3 signal source); TimeNoticeMask (GPS/BDS/GAL/GLO time reset bits); the affected signals as a bit mask (Table 7-164); and one 64-bit satellite mask per constellation. The second field is named "Pos type" but described as the number of tracked satellites; the manual's example has `NARROW_INT` there, so read it as a position type.
  - The UM980 (build 25621) outputs SPOOFINFO too, with ANTISPOOF off or on, and the second field is the position type (bench results 2026-11-13, UM980 SPOOFINFO).
- **PVT reliability:** `CONFIG PVT RELIABILITY <horizontal> <vertical> <doppler velocity>` (§4.36, Table 4-46). Each is 1 normal (default), 2 strict or 3 very strict. It applies to the single-point solution only, on the UM982 from build 17746 (ours is 18975). Not sent; a candidate if bad standalone epochs reach the filter.
- **PPSSTATUS** (msg ID 9000, §7.5.82, Table 7-152): 1 Hz, UM980 and UM982. Fields: status (0 no pulse, 1 pulse without guaranteed accuracy, 2 about 100–1000 ns, 3 better than 100 ns), the PPS GPS week and ms, the pulse phase error in ns, the offset to the observation time, and the PPS configuration. A candidate for gating the PPS time anchor and for the diagnostics page; not in the log set yet (about 24 + 60 + 4 B/s if added). The UM980 outputs it (bench results 2026-11-13, UM980 PPSSTATUS).
- **PPS keeps running after the fix is lost:** with `ENABLE`, PPS starts after the position is fixed and PPS has converged, and it continues for about 30 s after positioning stops (§4.32, Table 4-41). A PPS edge alone therefore doesn't prove a current fix; the parser still needs BESTNAVB's solution status. The manual lists `ENABLE` as the default, yet the UM982 shipped with `PPS DISABLE`. Valid periods are 50, 100, 200 … 20000 ms; UserDelay is ±100 000 000 ns.
- **`UNLOG <port>`** with no message stops every log on that port (§8.4). `UNLOGALL` isn't in the manual, so our `UNLOG COMx` is the documented form.
- **`RESET CONFIG`** (§8.2) clears the configuration except the serial ports, SIGNALGROUP, the log list and standby. Not used: provisioning starts from `FRESET`.
- **`CONFIG RTK TIMEOUT`** (§4.44, Table 4-53): 0 disables RTK; 1–1800 s is the maximum age of corrections (600 s at most without standalone authorisation).
- **RTK fix quality** (§4.44, Tables 4-54 and 4-55, UM980 and UM982; read 2026-11-16 for [Bench procedure: rejecting bad RTK fixes](#bench-procedure-rejecting-bad-rtk-fixes)):
  - `CONFIG RTK RELIABILITY <rtk> <adr>`: each 1 low, 2 normal, 3 relatively high, 4 high. The manual gives 3 as the default for both, but the bench UM980 arrived with `3 1` set (the [as-received config](../docs/receiver-configs/um980-as-received-2026-11-12.md)) and the AiO set for a UM981 sends `3 1` too, so the ADR value is low on the bench unit whatever the factory default is. The manual doesn't say what the ADR threshold acts on (ADR is the carrier-phase measurement).
  - `CONFIG RTK CN0THD 0|1`: 1 is a stringent C/N0 requirement for the RTK solution (default 0).
  - `CONFIG RTK MMPL 0|1`: 1 is a stringent multipath mitigation threshold (default 0).
  - `CONFIG RTK RESET` resets the RTK solution; a candidate for the firmware to send once it detects a wrong fix. `CONFIG RTK MPOS 1 66` appears in the example without a description.
  - `MASK <deg>` (§5.2) is the elevation mask for tracking, so it also takes the low satellites out of the solution (default 5°). `MASK CN0` and `MASK RTCMCN0` only limit which observations go into the OBSV and RTCM output, not the solution, so they are no C/N0 mask for RTK; `CONFIG RTK CN0THD` is. `MASK` with no argument lists the current masks.
  - `CONFIG PVT RELIABILITY` (above) is UM982 only and acts on the single-point solution, not on RTK.
- **`RTCMSTATUSB ONCHANGED`** (msg ID 2125, §7.5.86, ONCHANGED only) reports each received RTCM message type with its count, the base ID and the satellite and signal counts: the receiver's own view of the corrections it decodes. A candidate for [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md) diagnostics.
- **More product types in `VERSION`** (§7.5.2, updated in R1.16): besides 17 = UM982 and 18 = UM980, for example 40 = UMD982, 64 = UM980C, 65 = UM982C and 94 = UM982A. Identify accepts only 17 and 18, so a module built on one of the variants is reported as "unsupported receiver". Decide when one turns up (open question).

## Target configuration
Not part of the target: the raw observation logs for the SD log (`OBSVMCMPB` and the ephemerides `ONCHANGED`, web setting "raw observations"), set in RAM in the RUN state only and ignored by the boot check's UNILOGLIST count ([sd-card-logging.md](sd-card-logging.md), step 7).

| Item | UM980 single | UM982 single | UM982 dual | Why |
|---|---|---|---|---|
| Signals | `CONFIG SIGNALGROUP 2` | `CONFIG SIGNALGROUP 3 6` on build ≥ 10979, else `4 5` (same as dual) | `CONFIG SIGNALGROUP 3 6` on build ≥ 10979 (as the module ships), else `4 5` | All constellations and frequencies. The UM982 refuses `2 0` (bench results 2026-11-12), so UM982 single keeps the dual group and leaves the heading unused (no `CONFIG HEADING`, no UNIHEADINGB). `5 0` and `7 0` are accepted and turn the slave off. On the sky, `7 0` tracks the most master signals (about 119, against about 110 on `3 6`) but no Galileo E6, and gives BESTNAVB at 20 Hz with the plan's logs (bench results 2026-11-12, sky test and `7 0` rate test). `3 6` also gives 20 Hz, UNIHEADINGB included (`3 6` rate test). Confirm with RTCM coming in and the slave antenna connected |
| Heading mode | — | not sent | `CONFIG HEADING VARIABLELENGTH` | See "VARIABLELENGTH and the mount" |
| Heading reliability, offset | — | — | not sent (default 3, offset 0) | The firmware applies `baseline_yaw_b` itself |
| Rover mode | `MODE ROVER SURVEY` | same | same | The manual's mode for precision agriculture and survey. Set explicitly so a different firmware default doesn't matter |
| Doppler prediction | `CONFIG PSRVELDRPOS DISABLE` | same | same | No fake fixes into INSLIB, which does its own prediction. On the UM980, `CONFIG` lists it once it is set (either value) and not before (bench results 2026-11-12, UM980 CONFIG listing) |
| PVT engine | `CONFIG PVTALG MULTI` | same | same | Dual-frequency standalone solution (§4.35, Table 4-45). The default is AUTO (single-frequency with ionospheric estimation) on the UM980 and SINGLE on the UM982, so it is set on both. `CONFIG` lists `PVTALG MULTI` once it is set; with the default, no line appears (seen on the UM980, 2026-11-12) |
| RTK multipath threshold | `CONFIG RTK MMPL 1` | same | same | The stringent multipath mitigation threshold (§4.44, Table 4-55; default 0). In the indoor rotation test it halved the p95 error and the jumps against the bench unit's default without a clear cost in fix rate or satellites used (bench results 2026-11-18/20). It doesn't make indoor fixes trustworthy, and its cost outdoors with a partial sky view is not yet measured. The UM980 lists it in `CONFIG` once set; on the UM982 that is unknown, so a missing line is set in RAM on entering Run, as for PSRVELDRPOS, and only a wrong value counts as a mismatch. A receiver provisioned before this item (the bench unit) therefore gets it in RAM at every boot, not saved, until it is provisioned again |
| RTK correction age | `CONFIG RTK TIMEOUT 30` | same | same | The receiver drops its RTK solution once the corrections are older than 30 s (§4.44, Table 4-53; the UM980 shipped with 60 s, the UM982 build 18975 has 600 s as its factory default (read straight after `FRESET`, 2026-12-12), AgOpenGPS sends 600). INSLIB bridges outages itself, so a stale RTK fix should not be held long. Both receivers list `RTK TIMEOUT` in `CONFIG` even at the default (UM982 bench check 2026-12-12), so it is a required item: a receiver at another value gets provisioned |
| SBAS | `CONFIG SBAS DISABLE` | same | same | SBAS (EGNOS here) gives metre-level corrections only: RTK and PPP don't need them, and they would shift the single-point fixes the filter falls back to (§4.47, Table 4-58; disabled is the default, so this makes it explicit). The UM980 lists `SBAS DISABLE` in `CONFIG` even at the default (as-received config 2026-11-12); the UM982 lists no SBAS line until it is set, then `SBAS DISABLE` (bench check 2026-12-12). A required check item since 2026-12-12: a receiver without the line gets provisioned once and saves it. `SBAS TIMEOUT` lines are ignored |
| Position smoothing | `CONFIG SMOOTH RTKHEIGHT 0` | same | same | No receiver-side position smoothing, horizontal or vertical: INSLIB fuses the raw fixes and smoothing only adds lag and correlated error. `RTKHEIGHT` (RTK height smoothing, 0–100 epochs, 0 = off) is the only position smoothing the manual documents (§4.49, Table 4-62); there is no horizontal one, and all SMOOTH functions are off by default, so this makes the default explicit. `SMOOTH PSRVEL` (Doppler velocity in SPPNAV) stays at its default, off; `SMOOTH HEADING` is not sent (see above). The UM982 accepts it and lists `SMOOTH RTKHEIGHT 0` once set, not before (bench check 2026-12-12; the UM980 not yet checked). A required check item since 2026-12-12 |
| PPP service | `CONFIG PPP ENABLE E6-HAS` (build ≥ 11833) | same (build ≥ 11826) | same | Galileo HAS, so the position stays at decimetre level after RTCM stops: see "Galileo E6 HAS with RTK-assisted PPP". Required step and check item on those builds (UM980 not yet tried: if it refuses, provisioning fails twice and it is used as it is) |
| PPP frame | `CONFIG PPP DATUM PPPORIGINAL` (with E6-HAS) | same | same | The default: PPP positions in the service's own frame (Galileo HAS ≈ ITRF), sent so it's explicit. The frame offset against RTK is an open question in "Galileo E6 HAS with RTK-assisted PPP". Required step and check item with E6-HAS |
| PPP convergence threshold | `CONFIG PPP CONVERGE 10 20` (with E6-HAS) | same | same | PPP counts as converged below 10 cm horizontal / 20 cm vertical sd. A first value, to be tested ("PPP convergence threshold (to test)" below). The manual's syntax line says `CONVERGENCE`, but the UM982 refuses that (`PARSING FAILED GRAMMAR ERROR`) and takes `CONVERGE`, its example's spelling. No `CONVERGE` line is listed before it's set, so the default is unknown. Required step and check item with E6-HAS |
| Heading smoothing | — | `CONFIG SMOOTH HEADING 0 0` | same | Heading and pitch smoothing off (§4.49, dual-antenna products only, so UM982 only): the filter smooths. The UM982 accepts it in single mode too and lists `SMOOTH HEADING 0 0` once set (2026-12-12); required check item on the UM982 |
| PPS | `CONFIG PPS ENABLE GPS POSITIVE 100000 1000 0 0` | same | same | 1 Hz, rising edge, 100 ms wide. `ENABLE` outputs PPS only once time has converged, so there are no edges before time is valid. It keeps pulsing for about 30 s after positioning is lost (§4.32) |
| Port locks | none: `CONFIG RXTYPE` is never sent | same | same | Risk of bricking. All ports stay at the default AUTO |
| Baud | `CONFIG COM2 460800`, `CONFIG COM3 460800`, `CONFIG COM1 460800` | same | same | COM1 is the Pico's port, so it goes last. A PC on the USB-C (COM3) or on the COM2 pins finds the receiver at a known rate |
| Logs | `UNLOG COM1`, `UNLOG COM2`, `UNLOG COM3`, then `BESTNAVB COM1 0.05`, `STADOPB COM1 1`, `GPGSA COM1 1`, `GPGSV COM1 1`, `HWSTATUSB COM1 1` | same | the same, plus `UNIHEADINGB COM1 0.05` | See below |

Logs:
- **BESTNAVB at 20 Hz** (§7.5.21) is the INSLIB input: position, velocity, per-axis σ, differential age, satellite counts and solution type.
- **STADOPB at 1 Hz** (§7.5.98) gives the HDOP for GGA.
- **UNIHEADINGB at 20 Hz** (§7.5.101), dual mode only: the heading for `m.yaw` (see "Dual-antenna heading" below).
- **HWSTATUSB at 1 Hz** (§7.5.44) is for diagnostics only; nothing from it goes to INSLIB. It gives the receiver temperature (unconfirmed field), the three core supply voltages, the clock-drift flag and PLL_LOCK. Provisioned since 2026-12-12 and optional in the boot check, like GSA / GSV: a receiver provisioned before it gets it in RAM on entering Run (`LOG_BIT_HWSTATUS`, `um980_cfg.c`).
  - **Parser rule** (`um980_bin_decode_hwstatus()`): field 2 as a signed integer in thousandths of a °C, accepted from −40 000 to 125 000 (−40 to 125 °C); outside that, no temperature. `/status.json` `gnss.temp_c` (null when none arrived in 30 s) and `gnss.supply_v` [DC09, DC10, DC18]; the status page shows the temperature on the GNSS receiver chip. Not yet labelled unconfirmed there: the cold-start check below is the open step.
  - Not done: flagging DC09, DC10 or DC18 outside the manual's normal range.
  - No thermal warning threshold yet. Set one from field data.
  - **Why a saved 1 Hz log and not a poll:** the AiO v4.5 firmware sends a one-shot `HWSTATUSA` every 10 s instead (see the reference section below). A saved log uses the binary parser that already exists, comes back after `RESET`, and puts no command-queue traffic between RTCM frames.
- **GPGSA and GPGSV at 1 Hz** (§7.2.7, §7.2.9; NMEA text, `$GNGSA` per system and `$GPGSV` / `$GLGSV` / ... per signal) are not used by the firmware: the `um980` parser checks their checksum and passes them through to SW Maps (Bluetooth or USB, [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md)) for its skyplot. They are optional in the boot check: a receiver provisioned before them gets them in RAM on entering Run, as for MMPL, until it is provisioned again.
- **UTC for NMEA** comes from the leap-second field in the binary header (§7.5.1).
- **Bandwidth:** BESTNAVB is about 24 + 128 + 4 B, so at 20 Hz about 3.1 kB/s, under 7 % of 460800. HWSTATUSB adds about 24 + 44 + 4 B per second. In dual mode UNIHEADINGB adds about 24 + 44 + 4 B at 20 Hz, about 1.4 kB/s, so COM1 TX carries about 4.5 kB/s in total, about 10 % of 460800.
- **Height:** BESTNAV reports height above MSL plus the undulation. INSLIB wants ellipsoidal height = hgt + undulation; convert in the parser.

## Galileo E6 HAS with RTK-assisted PPP (planned)

`CONFIG PPP ENABLE E6-HAS` is in the target configuration since 2026-12-12 (below); `CONFIG RTKASITPPP` is not sent, as ENABLE is its default. The idea: run Galileo's free High Accuracy Service (HAS, corrections broadcast on E6) as the receiver's PPP service, and let an RTK fix speed up PPP convergence with `CONFIG RTKASITPPP`. The unit then keeps a decimetre-level position when RTCM stops (no Wi-Fi, NTRIP down, out of radio range), well past the 30 s `RTK TIMEOUT`, instead of falling back to a metre-level single-point fix. That matters most on the pole and the UAV, which often work away from a network, and helps INSLIB bridge long outages on the tractor.

From the manual (R1.16):

- **`CONFIG PPP ENABLE E6-HAS`** (§4.30, Tables 4-34/4-35) turns on HAS; `CONFIG PPP ENABLE E6-HAS ONLY` uses HAS alone, while `AUTO` lets the receiver pick among B2b-PPP, HAS and MADOCA (L6MDCPPP). `CONFIG PPP DISABLE` is the default. E6-HAS needs UM980 build ≥ 11833 or UM982 build ≥ 11826; both bench units are newer (25621 and 18975).
- **E6 must be tracked:** on the UM982 only SG `3 6` carries E6 (manual change log: "MADOCA-PPP and E6-HAS are supported in SG 3 6 mode"); on `7 0` the command is refused (bench results 2026-11-12, `7 0`). UM980 SG 2 lists Galileo E6. Both target groups therefore fit.
- **`CONFIG RTKASITPPP ENABLE|DISABLE`** (§4.45, Table 4-56): RTK results assist PPP convergence and positioning. **ENABLE is the default.** The applicable products are UM982, UMD982, UB9A0, UM981 and UM981S, **not the UM980**. The UM982 R4.10Build18975 release notes describe the effect: once RTK is fixed, PPP reaches cm level within 20 s under light obstruction and keeps cm level for more than a minute after RTK is lost ([docs/firmware/unicore/README.md](../docs/firmware/unicore/README.md)).
- **`CONFIG PPP TIMEOUT <s>`** (90–180 s, default 120; the bench UM980 arrived with 120) is the maximum age of the PPP corrections. **`CONFIG PPP CONVERGE <hor cm> <ver cm>`** sets the standard deviations at which PPP counts as converged (the syntax line says `CONVERGENCE`, which the UM982 refuses). **`CONFIG PPP DATUM WGS84|PPPORIGINAL`** picks the output frame (default PPPORIGINAL, the service's own frame).
- Output: BESTNAV then reports the PPP position types (`PPP_CONVERGING` = 68 up to `PPP_RTK`), which `um980_bin.c` already decodes and `ins_glue.c` labels "ppp".
- **`PPPNAV`** (msg ID 1026, §7.5.78, Table 7-148): the PPP solution on its own, whether or not BESTNAV shows it: solution status, position type (`PPP_CONVERGING`, `PPP`, …), lat / lon / height, undulation, datum, lat / lon / height sd, station ID, differential age, solution age, satellites tracked and used, and the signal masks. `PPPNAVA COM3 1` on the UM982 gives one line a second; indoors, just after `PPP ENABLE E6-HAS`, it read `INSUFFICIENT_OBS,NONE` (2026-12-12).

Target (E6-HAS sent since 2026-12-12; its effect still to be measured outdoors):

| Item | UM980 single | UM982 single / dual | Why |
|---|---|---|---|
| PPP service | `CONFIG PPP ENABLE E6-HAS` on build ≥ 11833 | same, build ≥ 11826 | HAS is free and global; B2b-PPP covers only the Asia-Pacific, MADOCA mainly Asia-Oceania. Sent and checked as a required item (since 2026-12-12; a UM980 that refuses it would fail provisioning twice and be used as it is): PPP DISABLE, another service or no line is a mismatch; `PPP TIMEOUT`, `CONVERGE` and `DATUM` lines are ignored. Whether `ONLY` or `AUTO` is better is open
| RTK-assisted PPP | not available (not an applicable product); check whether build 25621 accepts it anyway | `CONFIG RTKASITPPP ENABLE` | Default already, sent so the target is explicit and survives a different firmware default |

Open questions (bench, outdoors with RTCM, then RTCM cut):

1. **UM982 (build 18975): accepted** (bench check 2026-12-12, below). Does the UM980 (build 25621) accept `CONFIG RTKASITPPP`, and does its PPP converge faster after an RTK fix anyway? If it refuses, the command is UM982 only in the provisioning script (like the heading step) or an optional command.
2. **UM982: `CONFIG` lists `PPP ENABLE E6-HAS` (or `AUTO`, or `DISABLE`) and `RTKASITPPP ENABLE|DISABLE` once set; `RTKASITPPP` is not listed before it is set, and `PPP` shows only `PPP TIMEOUT 120` while never enabled** (2026-12-12). UM980 not yet checked. That decides required or optional check items, as for `RTK MMPL`.
3. HAS convergence time from cold without RTK, and accuracy after RTK loss over 1, 5 and 15 min, against the RTK reference and the single-point fix.
4. **Datum.** RTK positions are in the frame of the base station's coordinates (ETRS89 or ITRF, depending on how the base was surveyed); HAS is in the Galileo frame (close to ITRF), about 0.9 m from ETRS89 in Europe today (estimate from the ~2.5 cm/yr plate drift since 1989, not measured). Check whether the jump RTK → PPP shows such an offset, whether RTK assistance hides it, and whether `PPP DATUM WGS84` changes it. INSLIB would see an offset as a step in the position, so the position sigma for PPP types must cover it, or the firmware must estimate the offset while both are available.
5. The sigmas BESTNAV reports for PPP types: are they honest enough to feed to INSLIB (the 3σ share, as in "Bench procedure: rejecting bad RTK fixes")?
6. CPU and output-rate cost: does PPP on lower the 20 Hz BESTNAVB rate on `3 6` (UM982) or SG 2 (UM980)?

### PPP convergence threshold (to test)

`CONFIG PPP CONVERGE 10 20` is a first value, sent since 2026-12-12. It decides when the receiver calls PPP converged (`PPP` instead of `PPP_CONVERGING`), and so when BESTNAV hands it out as a converged solution. Too tight and PPP converges late or not at all; too loose and INSLIB gets "converged" fixes that are decimetres off.

**Test** (outdoors, open sky, then partial sky; RTCM off so RTK doesn't hide PPP, then RTCM on and cut to see RTKASITPPP's effect):
1. Log `PPPNAVA COM3 1` and `BESTNAVA COM3 1` on COM3 alongside the Pico's COM1 logs, from a cold start (`RESET`) with E6-HAS on.
2. Per threshold (`10 20` first, then for example `5 10`, `20 40`, `30 60`): time from start to `PPP_CONVERGING` and to `PPP`, the PPPNAV sd at the switch, and the error against a surveyed point (or the RTK median at that point) once converged, after 10, 30 and 60 min.
3. With RTCM: time to `PPP` after the RTK fix (the release notes claim cm within 20 s), and PPP's error at 1, 5 and 15 min after RTCM is cut, against the RTK median before the cut (this also shows the frame offset, open question 4 above).
4. Whether the PPPNAV sd is honest (error under 3 sd) and whether BESTNAV's type and sd match PPPNAV's.
5. Pick the threshold whose "converged" error fits INSLIB's use of the sd, and change `CFG_PPP_CONVERGE` in `um980_cfg.c` and the target table.

## Boot state machine (core 0, `firmware/core/drivers/um980/um980_cfg.c`)
1. **Detect:**
   - Set UART1 to 460800, send `VERSIONB`, and wait up to 500 ms for a VERSION frame (sync `AA 44 B5`, msg ID 37).
   - If there is no reply, scan 115200, 921600, 230400, 57600, 38400, 19200 and 9600.
   - If no rate answers, report "no receiver"; `core/gnss_rx.c` then hands UART1 to the ZED-F9P probe ([gnss-ublox-f9p.md](gnss-ublox-f9p.md)), and the two take turns until one answers.
2. **Identify:**
   - Accept type 18 (UM980, build ≥ 7923) or 17 (UM982, build ≥ 7650). Report any other type as "unsupported receiver".
   - Keep the model, serial number and firmware version for the diagnostics page.
   - The build is the number after `Build` in the VERSION frame's version field, or the whole field when there is no `Build`. Our UM980 on R4.10Build25621 sends only `25621` in VERSIONB, though `VERSIONA` shows `R4.10Build25621` (bench, 2026-11-14).
   - Work out the effective mode from the antenna-mode setting and the model ("Antenna mode" above). It picks the target-table column, and core 0 reports it to core 1.
   - **Find the port** (added 2026-12-25, state `port`): send `VERSIONA COM1`, `COM2`, `COM3` in turn, up to 1 s each. Only the port named gets the `#VERSIONA` log (seen on both UM982 modules), so the one that answers is ours. It must answer twice in a row, so a late reply can't name the wrong port. Nothing is written until the port is known; after two passes without an answer the driver reports an error and detects again after 5 s. The proof after provisioning keeps the port found before. Host test `firmware/tools/test_um980_port.c` (a simulated receiver); not yet run on a receiver.
3. **Check (fast path):**
   - Only when the receiver was found at 460800.
   - Send `CONFIG` and `UNILOGLIST` and compare the replies with the effective mode's column (text match on the `$CONFIG` lines and the log entries). In UM982 dual the `CONFIG` reply must also contain the HEADING VARIABLELENGTH line.
   - `UNILOGLIST` must show two logs (BESTNAVB, STADOPB), three in UM982 dual (plus UNIHEADINGB); GPGSA and GPGSV are optional (two more each with the Zero 2 W companion).
   - If everything matches, configuration is done: nothing is written to NVM, and boot takes about 1 s longer.
4. **Provision.** Runs on any mismatch (including a changed antenna mode or a swapped receiver), when the receiver was found at another baud, or from the "Reconfigure GNSS" action on the web page:
   1. `UNLOG` (quiets the current port), then `FRESET`. Switch UART1 to 115200.
   2. Wait **15 s**. Then send `VERSIONB` every 1 s until the receiver answers (error after 60 s).
   3. `CONFIG SIGNALGROUP` with the mode's value, and wait for the OK. Wait **15 s**, then probe until the receiver answers; this works whether or not it rebooted. Send `CONFIG` and check that it shows the new signal group.
   4. `UNLOG COM1`, `UNLOG COM2`, `UNLOG COM3`, `MODE ROVER SURVEY`, `CONFIG PSRVELDRPOS DISABLE`, `CONFIG PVTALG MULTI`, `CONFIG RTK MMPL 1`, `CONFIG RTK TIMEOUT 30`, `CONFIG SMOOTH RTKHEIGHT 0`, `CONFIG SBAS DISABLE`, `CONFIG PPP ENABLE E6-HAS`, `CONFIG PPP DATUM PPPORIGINAL` and `CONFIG PPP CONVERGE 10 20` (builds that support E6-HAS), on the UM982 `CONFIG SMOOTH HEADING 0 0`, `CONFIG PPS ENABLE GPS POSITIVE 100000 1000 0 0`, and in UM982 dual `CONFIG HEADING VARIABLELENGTH`. Wait for each OK.
   5. `CONFIG COMx 460800` for the two other ports, and for our own port last (COM1 in the steps below stands for it). Its reply is expected at the old baud (verify on the bench). After it, switch UART1 to 460800, wait 100 ms and probe with `VERSIONB`.
   6. `BESTNAVB COM1 0.05`, `STADOPB COM1 1`, `GPGSA COM1 1`, `GPGSV COM1 1`, `HWSTATUSB COM1 1`, and in UM982 dual `UNIHEADINGB COM1 0.05`.
   7. `SAVECONFIG` and wait for the OK.
   8. **Prove that it was saved:**
      - Send `RESET` and wait 15 s.
      - Detection must find the receiver at 460800, and the step 3 check must pass.
      - BESTNAVB (and UNIHEADINGB in dual) must arrive at 20 ± 1 Hz.
5. **Run:** UART1 RX goes to the binary log parser. RTCM forwarding starts.

**Mismatch case (setting dual, UM980 fitted):** the UM980 single column is the target, so a UM980 that already matches it passes the fast path and is not re-provisioned on every boot. Only the diagnostics warning shows.

**Command helper:**
- Writes `cmd` + CRLF and waits up to 1 s for the matching `$command,…,response: OK`. Retries 3×, and logs failures. `SAVECONFIG` gets **10 s**: the AgOpenWeb-HAT daemon allows that long for it (see "Reference: UM98x replies and timings" below). Measured on the UM980 at 115200 (bench results 2026-11-12): replies in 133–196 ms, `SAVECONFIG` in about 250 ms, so both waits have ample margin. Still to measure at 460800 on COM1 and on the UM982.
- Binary logs and command replies share COM1, so the RX parser separates `$`/`#` ASCII lines from `AA 44 B5` binary frames.
- Every step's result goes to the diagnostics page: state, last error, receiver model, effective antenna mode, serial number, firmware.

**`FRESET` timing.** The user specified a fixed 15 s wait after `FRESET`. After that wait, the firmware probes until the receiver answers instead of assuming it is ready.

## UART1 TX: one port for commands and RTCM
UART1 TX has a single owner, the driver of the receiver found (`gnss_rx_send_rtcm()` in `core/gnss_rx.c` routes RTCM to it); for a UM98x that is the `um980` driver (it serves both models: `um980_send_line()` for commands, `um980_send_rtcm()` for frames), fed by two queues:
- **RTCM queue:** whole, CRC-checked RTCM3 frames from the one correction source chosen by `rtcm_src.c` (Ethernet, Bluetooth or USB; [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md), [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)).
- **Command queue:** command lines from `um980_cfg.c` and, later, the web passthrough.

With the Zero 2 W companion, RTCM enters COM2 instead, and a third source appears: a serial-over-TCP session from a PC (`gnss_tcp` in [pico2-zero2w-usb-companion.md](pico2-zero2w-usb-companion.md)). It is a transparent byte stream, not command lines, so the arbiter doesn't queue it with the Pico's commands. While a session is open, the arbiter gives UART1 TX to it alone and holds the command queue.

Rules:
- Only whole RTCM frames or whole command lines are written, so the two never interleave inside a frame or a line.
- During provisioning, RTCM and serial-over-TCP bytes are dropped and counted. There is no fix yet, and stale corrections are useless.
- In "Run", commands go between RTCM frames.
- When a serial-over-TCP session closes, the Pico re-runs detection and the config check, because the PC may have changed anything.
- **Load:** RTCM at 1–3 kB/s is under 7 % of 460800. TX can use the FIFO or a DMA channel.
- No PIO state machine is needed for corrections.

## Dual-antenna heading (UM982 dual only)

### VARIABLELENGTH and the mount
In VARIABLELENGTH mode the receiver doesn't check the baseline length against a fixed value. That trades one integrity check for robustness when the length isn't known. But the INS treats the GNSS heading as the heading of the body, so the baseline must stay rigidly fixed to the IMU even though its length isn't configured.
- **Gate in the parser:** keep a running median of the reported baseline length. Mark the heading invalid when an epoch's length differs from it by more than a set tolerance (start at 5 cm, tune on the bench). A sudden change means a wrong fix or a moved antenna.
- If ANT2 is ever placed on something that moves relative to the cab (an implement, for example), its heading is not the tractor heading and must not be fed to the INS. Set the antenna mode to single in that case.
- The manual's own wording (Table 4-20, see "Facts from the manual") fits `FIXLENGTH` for a rigid bar, describes `VARIABLELENGTH` as for antennas whose distance changes dynamically, and `TRACTOR` as a slowly changing distance. Compare the three once on the bench. That is an open question; VARIABLELENGTH stays the decision.

### Where the offset is stored
`baseline_yaw_b` is an install setting, stored in Pico flash and editable on the web config page ([web-config-server.md](web-config-server.md)), next to the antenna mode. It is not stored in the receiver, so swapping a receiver doesn't lose it.

### INSLIB integration
`ins_measurements_t` already has an absolute yaw input made for this (`external/INSLIB/src/ins.h`, `ins_meas_yaw_t` and its comment "dual-antenna GNSS heading"):
- **`m.yaw.yaw_rad`** = wrap(heading_deg − `baseline_yaw_b`) × π/180. The heading is clockwise from true north, which is the same as NED yaw. Pitch isn't used at first.
- **`m.yaw.stddev_rad`:** UNIHEADING's heading σ in radians, with a floor (start at 0.1° × 1 m / baseline length from the datasheet figure, tune from logs). Receiver σ is usually optimistic.
- **`m.yaw.is_valid`** is true only when all of these hold:
  - The solution status is SOL_COMPUTED.
  - The position type is a fixed-ambiguity type (e.g. `NARROW_INT`; confirm the values on the bench).
  - The position type is not `INS`.
  - The baseline-length gate passes.
  - The log is no older than INSLIB's 500 ms limit (`INS_MAX_DELAY_MS`).
- **`m.yaw_delay_ms` / `yaw_delay_us`:** the same as the GNSS epoch, from the log's GNSS time against the PPS-anchored capture time.
- **One queue:** UNIHEADINGB and BESTNAVB go to core 1 through the same core 0 → core 1 queue, as separate items, each with its own time of validity, so their arrival order doesn't matter. Core 1 only gets a heading that passed the checks below, and fills `m.yaw` from it.
- **Auto-init:** with `auto_init` true, the INS bootstraps yaw from the external yaw measurement (`ins.h`, auto-init comment). In dual mode the yaw is then known before the tractor moves.
- **Mag:** fed to the INS in every antenna mode ([inslib-nav-suite.md](inslib-nav-suite.md), "Magnetometer"). In dual mode it has much less weight than the GNSS heading.
- What is lost with `automotive_mode` off: no course-over-ground aiding while the dual-antenna heading is invalid but the position is good (e.g. ANT2 shadowed). The gyro holds yaw over such gaps, with the magnetometer as a weak reference. Field logs should show how often that happens. If it does, revisit: feed course yaw from the firmware side as a second `m.yaw` source only when the UNIHEADING is invalid and the tractor is moving forward.

### Outputs
- **NMEA to SW Maps:** add `$GNHDT` (true heading, from the INS yaw) at 10 Hz, only once the INS heading is valid. SW Maps and other apps show it as the heading. GGA/RMC are unchanged.
- **`$PAOGI`** (on USB, and on Ethernet when a W5500 is fitted, [ethernet-w5500-agopenweb.md](ethernet-w5500-agopenweb.md)): the only Ethernet sentence, in every mode. Its heading field is the INS yaw, so nothing changes in dual mode except that the yaw is valid earlier.
- **Diagnostics page:** the heading solution status and position type, the baseline length and its median, heading σ, the count of gated epochs, and `baseline_yaw_b`.

## INSLIB init and the antenna mode
`automotive_mode` (yaw from GNSS course over ground) is an `ins_options_t` setting, fixed at `nav_suite_init()`. It follows the antenna mode: true in single mode, false in dual mode. INSLIB fuses course yaw and external yaw independently, and in dual mode course yaw adds no information and still pulls the wrong way when reversing. Since 2026-11-16 it also follows the platform in effect since boot: only a tractor or a fixed wing takes the course as its heading. On a survey pole or a multirotor it is off even with one antenna, because the direction of travel says nothing about where the body points; INS yaw then comes from the GNSS velocity while the unit moves and accelerates, and from the magnetometer if fitted ([inslib-nav-suite.md](inslib-nav-suite.md)).

The antenna-mode setting is read from flash at boot, before core 1 starts, so core 1 calls `nav_suite_init()` at once with `automotive_mode` = (setting is single). It does not wait for the receiver. The only re-initialisation is the mismatch case: setting dual, but Identify finds a UM980. Core 0 then reports single mode, and core 1 re-initialises the filter with `automotive_mode` true (re-align, then navigate), as a config change does ([web-config-server.md](web-config-server.md)). With no receiver at all, the filter runs ATTITUDE_ONLY in either setting.

## Core split
Everything here runs on core 0 ([rtos-decision.md](rtos-decision.md)): detection, provisioning, the parsers (including UNIHEADINGB, the baseline gate and the offset) and the TX arbiter. Core 1 gets GNSS samples only once state "Run" is reached; until then INSLIB runs without GNSS. Core 1 adds nothing for the UM982 except reading `m.yaw` and taking `automotive_mode` from the antenna mode at init.

## Firmware status
Done in the first demo (`firmware/`, built and run on a UM980 on the bench, see the bench results below; not yet on a UM982):
- `APP_GNSS_ANTENNA_MODE` in `firmware/core/app_config.h`, set from CMake with `-DGNSS_ANTENNA_MODE=single|dual` (default single).
- `firmware/core/drivers/um980/um980_cfg.c`: Identify accepts both receivers and picks the effective mode, the signal-group command and the target items; provisioning and the fast-path check follow the mode (`HEADING VARIABLELENGTH` and UNIHEADINGB only in dual). UM982 single uses the dual group (`3 6`, or `4 5` below build 10979), as in the target table. `CONFIG PVTALG MULTI` is sent on both receivers and is required in the fast-path check.
- `firmware/core/drivers/um980/um980.c` decodes UNIHEADINGB; `firmware/app/main.c` applies the fixed-type check, the baseline-length median gate, `baseline_yaw_b` (`APP_BASELINE_YAW_DEG`) and the σ floor, and sends the heading to core 1 as its own queue item with its own time of validity and delay. Core 1 fills `m.yaw` from it.
- `firmware/core/nav_filter.c` (run by core 1's loop in `firmware/app/nav_core1.c`) starts the filter at once from the setting and re-initialises only in the mismatch case. `APP_MODEL_WAIT_MS` is gone.

- The antenna-mode override from the web page, in flash, applied after a reboot ([web-config-server.md](web-config-server.md)).
- `GPGSA` / `GPGSV` at 1 Hz, passed through to SW Maps; optional in the check.

Not done yet:
- `$GNHDT` output (Bluetooth NMEA exists, [rtcm-over-bluetooth.md](rtcm-over-bluetooth.md); `$GNHDT` is not in it yet) and the dual-antenna diagnostics.

## Verification (bench, when implemented)
1. **Provisioning, per mode:** a factory-new UM980, a UM982 with setting single, and a UM982 with setting dual are each provisioned with no user action. The log shows every step OK and the total time (40–60 s, estimate, not yet measured).
2. **Power-cycle:** the fast path passes, no `FRESET` is sent, and BESTNAVB arrives at 20 Hz (UNIHEADINGB too in dual).
3. **Change one setting by hand** (e.g. `CONFIG COM1 115200` + `SAVECONFIG`). On the next boot it is detected and re-provisioned.
4. **`CONFIG` and `UNILOGLIST`:**
   - UM980 single: SIGNALGROUP 2, COM1/2/3 at 460800, no RXTYPE lock, the PPS line, PSRVELDRPOS DISABLE, PVTALG MULTI and RTK MMPL 1; two logs plus GSA / GSV.
   - UM982 single: SIGNALGROUP 3 6 (4 5 below build 10979), PVTALG MULTI; no UNIHEADINGB; two logs plus GSA / GSV; BESTNAVB at 20 Hz.
   - UM982 dual: SIGNALGROUP 3 6 (4 5 below build 10979), PVTALG MULTI, HEADING VARIABLELENGTH; three logs plus GSA / GSV.
   - Two more logs each with the Zero 2 W companion (`GPRMC` and `GPZDA` on COM2).
5. **Mode switching:**
   - A build with default single, UM980 fitted: single mode, `automotive_mode` true.
   - Same build: swap to a UM982 with ANT2, set dual and `baseline_yaw_b` on the web page, reboot. The receiver is re-provisioned to dual, and heading reaches `m.yaw`.
   - Set single again and reboot: re-provisioned to UM982 single, no UNIHEADINGB.
   - Setting dual with a UM980 fitted: the warning shows, the UM980 single table is used, the filter re-initialises once with `automotive_mode` true, and the next boot passes the fast path (no provisioning loop).
6. **RTCM** from SW Maps flows into COM1 while the logs stream:
   - The receiver reaches RTK fixed.
   - BESTNAVB stays at 20 Hz with no CRC errors.
   - A command sent during the RTCM stream still gets its OK.
7. A PPS edge arrives on the GPIO at 1 Hz after the fix, and none before.
8. **Dual mode:**
   - Static heading: with antennas on a bar at a known azimuth (surveyed points or a known building edge), the heading matches within the receiver's σ, and `baseline_yaw_b` is checked.
   - Drive test: log UNIHEADING, BESTNAV and the INS yaw. INS yaw tracks the GNSS heading; at standstill and when reversing, yaw holds (no 180° drag); after power-on, yaw is valid before the tractor moves. Replay the logs with `external/INSLIB/tools/replay.c`, with and without `m.yaw`, and compare.
   - Baseline gate: loosen ANT2 or shadow it. The gate rejects the epochs, the diagnostics count them, and INS yaw coasts on the gyro.
9. **Open questions to settle on the bench:**
   - ~~The acknowledgement and error text on a UM980.~~ The same as on the UM982, plus more error forms (bench results 2026-11-12, UM980 replies).
   - That the UM980 module has the same port mapping as the UM982 module (USB-C = COM3, pins = COM1 and COM2).
   - ~~The UM980 module's firmware build.~~ It runs R4.10Build25621, the latest we have, so no flash is needed (2026-11-12).
   - At which baud the `CONFIG COM1` reply arrives.
   - ~~Whether UM980 SG 2 really gives 20 Hz.~~ It does (bench results 2026-11-12, UM980 rate test), so SG 8 isn't needed.
   - ~~Whether the UM982 accepts `SIGNALGROUP 2 0`.~~ It doesn't (bench results 2026-11-12), so the target table's fallback is used.
   - Whether `7 0` would serve UM982 single mode better than `3 6`. Tracking is settled (bench results 2026-11-12, sky test): `7 0` gains BDS B2a and B2b and loses Galileo E6. Its BESTNAVB rate is 20 Hz (bench results 2026-11-12, `7 0` rate test). Still open: which of those signals the NTRIP base sends (E6 only helps RTK if the base sends it), and 20 Hz with RTCM coming in.
   - Which signals ANT2 tracks in groups 6 and 5 (the sky test had no slave antenna). Group 6 is expected to lack GLONASS, which matters for heading.
   - Whether `CONFIG SBAS ENABLE` makes the receiver track EGNOS. No SBAS was tracked in any group.
   - ~~Whether SG 3 6 reaches 20 Hz for BESTNAVB and UNIHEADINGB together.~~ It does without a slave antenna (bench results 2026-11-12, `3 6` rate test). Repeat with ANT2 connected and a real heading solution.
   - ~~What causes the occasional 1 s gap in BESTNAVB.~~ It is a start-up effect: after the log commands, the receiver sends one BESTNAVB on the whole second and the 20 Hz stream starts one second later. In steady state no epoch was lost in 10 min (bench results 2026-11-12, UM980 gap capture). Seen on the UM980; the UM982 results came from the same script, so the same cause is very likely there.
   - Whether a factory-new receiver is already at the target signal group. If so, there is no reboot after `CONFIG SIGNALGROUP`.
   - Whether the UM982 accepts `CONFIG PVTALG MULTI` and then lists it in `CONFIG`, as the UM980 does. The fast-path check requires the line, so a UM982 that doesn't list it would be re-provisioned on every boot (up to the two-attempt limit).
   - Whether the UM982 accepts `CONFIG PSRVELDRPOS DISABLE` and whether it then shows in `CONFIG` (it doesn't appear as shipped). The UM980 accepts it and lists it once set, with either value (bench results 2026-11-12, UM980 CONFIG listing). On the UM980 it is still listed after `SAVECONFIG`, `RESET` and a power cycle (bench results 2026-11-12, UM980 SAVECONFIG persistence). Until the UM982 is known, the firmware keeps treating a missing line as unknown and resends the command on entering Run.
   - Whether epochs with 0 satellites and an HDOP of 9999 appear in BESTNAVB / STADOPB, as the AiO v4.5 firmware sees in a UM982's GGA ("Comparison: the AgOpenGPS UM982 settings"), and that the parser rejects them. None in 10 min on the UM980 indoors (15 to 19 satellites in the solution throughout, bench results 2026-11-12, UM980 gap capture); still to watch for on the UM982 and in the field.
   - Whether HWSTATUS field 2 really is the temperature in thousandths of a °C. Read it right after a cold power-on and again after 30 min of running; it should rise. Compare it with a thermometer on the module shield. Check the UM980 as well as the UM982. On the UM982 a read-only first check can be done now with the module on the PC: send `HWSTATUSA COM3` once and look for a plausible value. On the UM980 (already warm) it read about 60 000 and rose from 59.9 to 61.1 over 10 min (bench results 2026-11-12, UM980 gap capture), which fits °C × 1000. A one-shot `HWSTATUSA COM3` on 2026-11-13, with only its five 1 Hz NMEA logs running, read 56 204 (about 56.2 °C; supplies 0.908, 1.014, 1.805 V). Cold start on 2026-12-12 (UM982 Build18975, single antenna, on flow's bench after a couple of hours off, room 21.3 °C by the BMP581; HWSTATUSB parsed by the firmware, `/status.json` every 2 s): 42.6 °C at the first HWSTATUS, about 8 s after power-on, then 45.7 °C at 30 s, 49.0 at 1 min, 62.5 at 5 min, 69.8 at 10 min, 73–75 from 30 to 45 min. Supplies steady at 0.908–0.914, 1.025–1.031 and 1.816–1.828 V. It rises like a die temperature, so the field is a temperature, but whether it is true °C (a 21 °C jump in the first 8 s is possible for a die sensor, or the field has an offset) needs the thermometer on the module shield, still open. The boot check passed without HWSTATUSB in the saved logs (no FRESET), and it was set in RAM as designed.
   - The UNIHEADING position-type values that mean a fixed heading, and the heading latency against BESTNAV in the same epoch.
   - FIXLENGTH, VARIABLELENGTH and TRACTOR against each other on the rigid bar (heading σ, time to fixed heading, behaviour when ANT2 is shadowed), and what `CONFIG` shows after TRACTOR then VARIABLELENGTH are sent (the AgOpenGPS file sends both).
   - Whether each receiver outputs `PPSSTATUSB`, and what PPSSTATUS reports before the fix, at RTK fixed and in the 30 s after the antenna is disconnected. The UM980 outputs PPSSTATUSB and reads status 3 with a single fix (bench results 2026-11-13, UM980 PPSSTATUS); before the fix, the holdover, RTK fixed and the UM982 are still open. The UM980 also outputs SPOOFINFOB; indoors with ANTISPOOF off or on the spoofing flag and every mask stayed 0, with position type SINGLE (bench results 2026-11-13, UM980 SPOOFINFO). Anti-spoofing is out of scope for now, so the UM982 SPOOFINFOB check is not planned.
   - What Identify should do with a module built on a UM980C / UM982C / UM982A (VERSION types 64, 65, 94), if one turns up.
   - The 5 V current of each module at 20 Hz (the UM982 datasheet's 600 mW is for 10 Hz), and the module's COM1 and PPS logic level (3.3 V expected).
   - Which receiver settings reject the bad RTK fixes seen indoors on 2026-11-16, and what they cost in fix rate: see the next section.

## Bench procedure: rejecting bad RTK fixes
Written 2026-11-16, not yet run.

**Why:** in the overnight bench log of 2026-11-16 (`overnight_20261116.bin` on dietpi; the UM980 through `um980_bridge.py`, antenna indoors on purpose, RTCM from rtkbase) the receiver switched between RTK fixed and float every 5–20 min with 0.5–1.5 m jumps while it reported about 2 cm sd, and held a wrong fix about 8 m east and 8 m low for about 7 min. INSLIB followed it. The receiver should reject those fixes itself before the filter has to. Indoors is the hard case on purpose: multipath and weak signals are what make wrong fixes, and a setting that helps there is worth checking outdoors after.

**Candidates** (manual facts in "More from the manual (R1.16)" above), one per run, from the bench unit's current state (`RTK RELIABILITY 3 1`, `CN0THD 0`, `MMPL 0`, elevation mask 5°):

| Run | Setting sent | What it should change |
|---|---|---|
| A | none (baseline, a second night like 2026-11-16) | how much two nights of the same setup differ |
| B | `CONFIG RTK RELIABILITY 4 1` | stricter ambiguity validation |
| C | `CONFIG RTK MMPL 1` | multipath, likely the main cause indoors |
| D | `CONFIG RTK CN0THD 1` | weak, reflected signals left out |
| E | `MASK 15` | low satellites left out (indoors they are mostly reflections) |
| F | `CONFIG RTK RELIABILITY 4 3` | the ADR threshold too, if B helps but not enough |
| G | the helpful ones together | whether they add up, or the receiver never fixes |

**Setup:** as on 2026-11-16, so runs compare: the same antenna in the same place, the UM980 on miniPi with `um980_tcp_relay.py`, the Pico on dietpi with `um980_bridge.py` and RTCM from rtkbase, the USB log recorded with `firmware/tools/field_log.py` on dietpi. Don't move the antenna between runs; if it moves, start again with run A.

**Each run:**
1. Stop the bridge (the relay takes one client). Connect to the relay port from a short script and send the setting, then `SAVECONFIG`; read `CONFIG` (and `MASK` for run E) to see it is listed. Undo the previous run's setting in the same go (send its old value), so only one differs from the baseline.
2. Restart the bridge and reset the Pico. The boot report must say the configuration matches and nothing was written: the driver doesn't compare the RTK and MASK lines, so a match keeps them; a provisioning (FRESET) would wipe them, so then send the setting again.
3. Record at least 8 h, overnight. The jumps came every 5–20 min and the wrong fix once a night, so a shorter run can't show a difference in wrong fixes. Note the start and end in UTC and that nothing else changed (rtkbase up, no gap in RTCM: `diff_age_s` in the GNSS CSV).
4. Decode with `field_log.py decode` and count from `gnss.csv` (`pos_type` 48–50 are the fixed solutions L1_INT, WIDE_INT and NARROW_INT; 34 NARROW_FLOAT; 16 SINGLE; §7.5.21).

**What to count per run:**
- **Fix rate:** the share of epochs fixed, the number of fixed episodes and their median length, and the time to first fix after the reset.
- **Reference position:** the median of the fixed epochs of run A, the same for every run. The antenna doesn't move, so a correct fix lands within a few cm of it; no surveyed point is needed.
- **Wrong fixes:** a fixed episode whose median is more than 0.2 m horizontally or 0.3 m vertically from the reference. Count them, their length and their offset.
- **Jumps:** the number of steps over 0.3 m between consecutive epochs, and at which change of `pos_type` each happens (fixed to float, float to fixed, or within a fixed episode).
- **Honesty of the sd:** for fixed epochs and for float epochs, the share whose offset from the reference is under 3 × the reported sd (`sd_lat_m`, `sd_lon_m`, `sd_hgt_m`). Near 99 % means the sd can be fed to INSLIB as it is; far below means the firmware has to inflate it.
- **Satellites:** the median `n_used` in fixed epochs (a stricter setting that leaves too few satellites shows here first).

**Decision:** a setting goes into the target configuration (and into `um980_cfg.c` as an item sent at provisioning and checked on the fast path) when it removes most wrong fixes and big jumps without cutting the fixed share by more than half of what it was in run A; a setting that only lowers the fix rate stays out. Record each run as a "Bench results" section below with this table filled in, then check the kept settings outdoors with a clear sky, where the fix rate must stay near 100 %. Repeat on the UM982 (same commands; `CONFIG PVT RELIABILITY` for the single-point epochs there) once it is wired. The INSLIB side (whether it rejects such fixes, the sd fed to it on float, recovery after a run of rejections) is a separate question in the same `TODO.md` item.

**Rotation instead of one setting per night** (chosen 2026-11-18, when the bench had about 35 h free): the settings take turns in 45 min blocks, shuffled in each cycle, so each samples the same mix of satellite geometry and time of day, and a night-to-night difference can't pose as a setting's effect. `firmware/tools/rtk_settings_test.py` runs on miniPi straight on the receiver's USB-C (COM3, 115200), without the Pico or the bridge. At each block it sets all four values explicitly (`CONFIG RTK RELIABILITY`, `CONFIG RTK CN0THD`, `CONFIG RTK MMPL`, `MASK`) and sends `CONFIG RTK RESET`. It forwards CRC-checked RTCM frames from rtkbase and logs BESTNAVA at 5 Hz and RTKSTATUSA at 1 Hz. Nothing is saved; a `RESET` at the end restores the saved configuration. The configurations are run A's baseline (`base`: `3 1`, 0, 0, 5°), `rel4` (`4 1`), `adr3` (`3 3`), `mmpl`, `cn0`, `mask15`, and `strict` (`4 3`, CN0THD 1, MMPL 1, 15°), which replaces run G because the helpful ones aren't known in advance. `firmware/tools/rtk_settings_analyze.py` computes the figures above per setting. It takes the reference from the median of all the run's fixed epochs and also counts the blocks that start already fixed, which would show that `CONFIG RTK RESET` doesn't clear a fix.
- **Dry run (2026-11-18, two 2 min blocks):** the UM980 (R4.10Build25621) accepts every command with OK, `CONFIG` then lists `RTK RELIABILITY`, `RTK MMPL`, `RTK CN0THD` and `MASK 15.0`, and also `CONFIG RTK RESET` as a line of its own (not saved, so gone after `RESET`). RTCM: 0 bad frames, longest gap 1.0 s. After `RTK RESET` with `strict`, about 40 s of PSRDIFF came before float; with `base` it was float from the first epoch, at a reported sd of 3–5 m.
- **Long run:** started 2026-11-18 20:22 on miniPi (`~/rtktest/runs/20261118_2021`), ended 2026-11-20 07:30 after 47 blocks (4.5–5.25 h per setting) with `RESET` OK. Results in "Bench results (2026-11-18/20, UM980 RTK settings rotation)" below: only `CONFIG RTK MMPL 1` is kept.

## Bench procedure: RTK settings against multipath outdoors (UM980 and UM982)
Written 2026-12-12, not yet run.

**Why:** the indoor rotation of 2026-11-18/20 (results below) couldn't separate the settings. Indoors nearly every fix was wrong, so no setting could show that it removes wrong fixes while keeping right ones. `CONFIG RTK MMPL 1` went into the target configuration as the least bad, but it hasn't been shown to help, and its cost with a partial sky view is unknown. `CONFIG RTK CN0THD 1` and a stricter `CONFIG RTK RELIABILITY` haven't been tested where a correct fix exists, and none of the three has been tested on the UM982. This test checks all three **outdoors, in multipath, on both receivers**, where a correct fix exists and the fix rate matters.

**Settings** (manual facts in "More from the manual (R1.16)"; one rotation with all of them, elevation mask 5° throughout, since `mask15` only cost fixes indoors):

| Name | `RTK RELIABILITY` | `RTK CN0THD` | `RTK MMPL` | Question |
|---|---|---|---|---|
| `base` | `3 1` | 0 | 0 | reference: the receiver as before `MMPL 1` was added |
| `mmpl` | `3 1` | 0 | 1 | today's target: does MMPL help against multipath, and at what cost in fix rate? |
| `cn0` | `3 1` | 1 | 0 | do weak (reflected) signals left out mean fewer wrong fixes? |
| `rel4` | `4 1` | 0 | 0 | stricter ambiguity validation |
| `rel44` | `4 4` | 0 | 0 | the ADR threshold strict as well (`3 3` was no better than `3 1` indoors) |
| `mmpl_cn0` | `3 1` | 1 | 1 | do MMPL and CN0THD add up? |
| `mmpl_rel4` | `4 1` | 0 | 1 | do MMPL and RELIABILITY 4 add up? |

`rel44`, `mmpl_cn0` and `mmpl_rel4` are new entries for `CONFIGS` in `firmware/tools/rtk_settings_test.py`; choose the set for each run with `--configs`. The analysis is `firmware/tools/rtk_settings_analyze.py`, as before.

**Sites**, one run each, the antenna fixed on a tripod or a pole in a holder that doesn't move between blocks:

1. **Open sky** (control): every setting should fix close to 100 % and be right. A setting that loses fixes here is out, whatever it does elsewhere.
2. **Partial sky:** about 2 m from a building wall or a large metal surface (a car, a shed), with part of the sky blocked. Strong reflections, the case MMPL is for.
3. **Trees:** under or beside deciduous or conifer trees, weak and attenuated signals, the case CN0THD is for.

For the tractor case, add a run with the antenna on the cab roof next to the beacon and the mirrors, once the unit is on the tractor.

**Reference position:** the median of the fixed epochs can't serve as the reference at a multipath site, since wrong fixes pull it. Survey the antenna point first instead: 30 min of open-sky RTK on the same point (move the tripod only for that), or a nail measured with the survey pole. For the partial-sky and tree sites where no open-sky point is near, use a point a few metres away in the open and a tape offset, as indoors. The `--ref` and the `--wrong-h` / `--wrong-v` thresholds follow from that (0.05 / 0.10 m with a surveyed point, looser with a tape offset).

**Receivers:** the same rotation on the UM980 (build 25621) and the UM982 (build 18975, single antenna on `3 6`, slave antenna disconnected or both antennas connected, noted per run). Both on the same antenna through a splitter if one is at hand, so they see the same sky at the same time; otherwise one after the other at the same site and time of day. The UM982 is run on a host whose USB doesn't corrupt its traffic (not miniPi's hub: a Pi 5 such as flow, or the PC).

**Each run:**
1. Check the receiver first: `CONFIG` shows the signal group, `RTK TIMEOUT 30` and nothing unexpected. The script sets all three RTK values and the mask explicitly in each block, so the saved state doesn't matter, and it saves nothing.
2. Blocks of 20 min (outdoors the fix comes in seconds to a minute, so shorter blocks than indoors are enough), shuffled per cycle, at least 3 h per site so each setting gets about 5 blocks.
3. A clean restart per block: `CONFIG RTK RESET` left most indoor blocks already fixed. Try `CONFIG RTK TIMEOUT 0` (which disables RTK, §4.44) then `CONFIG RTK TIMEOUT 30` at each block start in a short dry run; if the receiver then starts from float, the script does that, else note that time-to-fix figures mean nothing.
4. RTCM from rock (`--rtcm-host`), with the base's distance noted; no gap over 30 s (that would end RTK with the new timeout).

**What to count per setting and site** (as in the indoor procedure): fixed share and time to fix after the restart; wrong fixes (episodes off by more than the threshold) and their length; jumps over 0.3 m per hour and at which change of `pos_type`; fixed and float error p95; the share of fixed epochs whose error is under 3 × the reported sd; median satellites used.

**Decision**, per receiver:
- A setting stays in (or goes into) the target when, at the multipath sites, it removes most wrong fixes and big jumps, or clearly lowers the fixed p95 error, without cutting the fixed share by more than a quarter of `base`'s, and it costs nothing at the open-sky site.
- `MMPL 1` is taken out again if it doesn't beat `base` at any site, or costs fixes at the open-sky site.
- A setting that helps on one receiver only becomes a per-model item in `um980_cfg.c` (like the heading step).
- Settings that are kept get a row in the target table, a provisioning step and a check item (`CONFIG` lists all three once set on the UM980; check that on the UM982 in step 1).
- Record each run as a "Bench results" section below.

## Bench results (2026-11-06, UM982 module on a PC over USB-C)
The module was connected to a PC through its USB-C port (CH340 USB-serial bridge, Windows COM10). Only read-only queries and one-shot logs were sent, and nothing was saved. The antennas weren't connected or had no sky view: BESTNAV and UNIHEADING reported `INSUFFICIENT_OBS`, so heading, rate and fix tests are still open.

- **Identity:** `"UM982","R4.10Build18975"`, product type 17. Build 18975 is above every build limit in this plan (7650 for `MODE ROVER`, 10979 for 20 Hz on SG 3 6).
- **The USB-C port is COM3.** A one-shot `VERSIONA COM3` arrived on the USB port, and `VERSIONA COM1` / `VERSIONA COM2` didn't. The module's only active log is `KSXT COM3 0.1`, and that is what streams on the USB port. The user confirmed that the module's two UART pin pairs are **COM1 and COM2**. The port assignment in all plans follows from this: Pico on COM1, Zero 2 W companion on COM2, USB-C (COM3) left for a PC.
- **Command replies confirmed:**
  - OK: `$command,<cmd>,response: OK*cs`.
  - Error: `$command,<cmd>,response: PARSING FAILED GRAMMAR ERROR,<token>*cs`, for example for `VERSIONA COM1 ONCE`. A one-shot log is requested as `<LOG>A <port>` with no trigger word.
- **`CONFIG CMDFORMAT 0`** is listed on the UM982, although the manual doesn't list the command for the UM980. Leave it at 0 (no checksum).
- **As the module ships** (`CONFIG` and `MODE` replies):

| Item | As shipped | Target (UM982 dual) |
|---|---|---|
| Signals | `SIGNALGROUP 3 6` | `3 6` on build ≥ 10979 |
| Heading | `HEADING VARIABLELENGTH`, `HEADING RELIABILITY 3` | already matches |
| Mode | `MODE ROVER UAV DEFAULT` | `MODE ROVER SURVEY` |
| PPS | `PPS DISABLE` | `PPS ENABLE GPS POSITIVE 100000 1000 0 0` |
| Ports | COM1, COM2, COM3 at 460800 | already matches |
| Logs | `KSXT COM3 0.1` | `UNLOG`, then BESTNAVB, STADOPB, HWSTATUSB, UNIHEADINGB on the Pico's port |
| Other | `ANTENNA POWERON`, `SBAS DISABLE`, `PPP ENABLE E6-HAS`, `RTK TIMEOUT 60`, `ANTIJAM AUTO` | not touched by this plan, except `RTK TIMEOUT` (now 30) and `SBAS DISABLE` (now in the target) |

- **Consequences:**
  - A new module fails the fast-path check (mode, PPS, logs) and gets provisioned on first boot, as intended. In single mode the signal group differs too.
  - `PSRVELDRPOS` doesn't appear in the `CONFIG` reply (open question above).
  - The module ships at 460800 on every port, so detection finds it on the first baud tried.

## Bench results (2026-11-12, UM982 signal-group sweep)
Same module, build 18975, on COM10 through the USB-C port (COM3). At the start it was at `SIGNALGROUP 4 5` with all ports at 115200, not the shipped `3 6` and 460800, so it had been changed since 2026-11-06. Every form of `CONFIG SIGNALGROUP` was sent: master only 0–11, and every pair 0–11 × 0–11 (156 commands). After each OK the script waited for the reboot, probed with `VERSION` and read `CONFIG`. At the end `4 5` was restored. No antenna had a sky view, so rate and tracking weren't checked.

| Command | Reply | `CONFIG` shows | Back (s after OK) |
|---|---|---|---|
| `3 6` | OK | `3 6` | ~10 |
| `4 5` | OK | `4 5` | ~10 |
| `5 0` | OK | `5 0` | ~10 |
| `7 0` | OK | `7 0` | ~9 |
| `5` | OK | `5 0` | ~10 |
| `7` | OK | `7 0` | ~9 |
| all other 150 | `PARSING FAILED GRAMMAR ERROR,` | unchanged | — |

- **`2 0` and `2` are refused.** UM982 single mode uses the target table's fallback.
- **Groups 5 and 7 are accepted on the UM982**, although Table 4-61 lists them only for other products. Both turn the slave antenna off.
- **The second parameter is required**, except for `5` and `7`.
- **The reboot takes about 10 s** from the OK until `VERSION` answers again: a 3 s pause, then 6–7 s of probing. The 15 s wait in the boot sequence is enough.
- Script: a Python/pyserial loop over the commands. It sends each one, waits up to 3 s for the `$command` reply, and after an OK probes `VERSION` once a second (60 s limit) before reading `CONFIG`.

## Bench results (2026-11-12, UM982 signal-group sky test)
Same module, build 18975, on miniPi over the USB-C port (COM3, `/dev/ttyUSB0`, 115200). Only the master antenna (ANT1) was connected, with a clear sky view, so these are master-antenna figures only. Each accepted group was measured twice, in the order `3 6`, `4 5`, `5 0`, `7 0`, `7 0`, `5 0`, `4 5`, `3 6` (19:22–19:52 local time), so the change in the sky over the run roughly evens out. For each run the script set the group, waited for the reboot, waited 150 s for tracking to settle, then decoded 60 epochs of `OBSVMB COM3 1` (1 Hz). It counted each satellite × signal with a measurement, and how many of those had carrier-phase lock (tracking status bit 10). Signal type and system come from the tracking status word (Table 7-182). At the end the script sent `FRESET`.

| Group | Satellites | Signals (run 1 / run 2) | Phase-locked |
|---|---|---|---|
| `7 0` | 40 / 41 | **117 / 121** | 111 / 114 |
| `3 6` | 40 / 38 | 112 / 107 | 109 / 102 |
| `4 5` | 40 / 37 | 96 / 89 | 92 / 86 |
| `5 0` | 40 / 37 | 79 / 75 | 73 / 72 |

Signals per epoch, mean of both runs (C/N0 was 35–45 dB-Hz throughout and doesn't separate the groups):

| Signal | `3 6` | `4 5` | `5 0` | `7 0` |
|---|---|---|---|---|
| GPS L1C/A | 10.5 | 10.5 | 10.9 | 11.0 |
| GPS L2C / L2P | 8.5 / 2.0 | 8.5 / 2.0 | 8.9 / 2.0 | 8.8 / 2.0 |
| GPS L5 | 6.0 | 6.0 | — | 6.5 |
| GLO G1 / G2 | 8.0 / 7.0 | 7.8 / 7.2 | 8.0 / 7.2 | 8.0 / 6.7 |
| GAL E1 / E5b | 9.9 / 10.0 | 9.5 / 9.5 | 9.0 / 9.0 | 11.0 / 11.0 |
| GAL E5a | 10.0 | 9.5 | — | 11.0 |
| GAL E6 | 9.0 | — | — | — |
| BDS B1I / B3I | 10.5 / 10.5 | 10.5 / 10.5 | 10.5 / 10.2 | 10.5 / 10.5 |
| BDS B2I | — | 1.0 | 1.0 | 1.0 |
| BDS B1C | 7.5 | — | — | 7.0 |
| BDS B2a / B2b | — | — | — | 7.0 / 7.0 |
| SBAS, QZSS, NavIC | — | — | — | — |

- **Every group sees the same satellites.** The difference between them is signals per satellite.
- **`7 0` tracks the most signals** but **no Galileo E6**, against Table 4-60. It is the only group with BDS B2a and B2b.
- **`3 6` is the only group with Galileo E6.** Its BDS third frequency is B1C, not B2a (footnote 6, build < 23575).
- **`5 0` drops GPS L5 and Galileo E5a**, so it is a dual-frequency group.
- **No SBAS in any group.** `CONFIG` listed no SBAS item, and `CONFIG SBAS ENABLE` wasn't tried.
- **After `FRESET`:** `SIGNALGROUP 4 5`, every port at 115200, `MODE ROVER UAV`. A plain `MODE ROVER` also reads back `MODE ROVER UAV`, so the target table's explicit `MODE ROVER SURVEY` is needed to get the survey profile.
- Script: Python with `termios` (no pyserial on miniPi). It parses OBSVMB as 40-byte records after a 4-byte count (§7.5.67) and checks the CRC-32 of each frame.

## Bench results (2026-11-12, UM982 on `7 0`: baud, E6 and navigation rate)
Same module and setup as the sky test (master antenna only, on the sky, miniPi over USB-C).

- **Config saved:** `CONFIG SIGNALGROUP 7 0`, then `CONFIG COM1 460800`, `CONFIG COM2 460800`, `CONFIG COM3 460800` and `SAVECONFIG`, all OK. The `CONFIG COM3` reply didn't arrive at the old baud (115200); the receiver answered at 460800 at once. After two `RESET`s it came back at 460800 on `7 0`, so the save holds. The mode stays `MODE ROVER UAV` (factory default). The module is left in this state.
- **No E6 on `7 0`, confirmed.** Over 120 epochs at 1 Hz, Galileo showed only signal codes 2 (E1C), 12 (E5a) and 17 (E5b), about 10 satellites each. Codes 18 (E6B) and 22 (E6C) never appeared. `CONFIG PPP ENABLE E6-HAS` is refused on `7 0` (`PARSING FAILED GRAMMAR ERROR,Type error, does not su[pport]…`). That matches the R1.16 change log: E6-HAS and MADOCA-PPP in SG 3 6, B2b-PPP in SG 7.
- **Navigation rate** (40 s per row, BESTNAVB header times, CRC-checked, solution `SINGLE` throughout, no RTCM):

| Logs on COM3 | Rate | Epoch spacing | Receiver CPU idle |
|---|---|---|---|
| `BESTNAVB 0.1` | 10.0 Hz | 100 ms, all | 84 % |
| `BESTNAVB 0.05` | 19.5 Hz | 50 ms, plus one 1 s gap | 70 % |
| `BESTNAVB 0.05`, `STADOPB 1`, `HWSTATUSB 1` (the target set) | 19.5 Hz | 50 ms, plus one 1 s gap | 70 % |
| the same plus `OBSVMB 1` | 20.0 Hz | 50 ms, all | 70 % |
| `BESTNAVB 0.02` | refused: `PARSING FAILED FIELD OUT OF RANGE,Period 0.02 is not supported for this log message!` | — | — |

  - **20 Hz is the maximum.** Each of two runs had one 1 s gap (about 20 epochs missing). Later traced to a start-up effect (bench results 2026-11-12, UM980 gap capture).
  - CPU idle is header byte 3 (§7.5.1). It drops from 84 % at 10 Hz to 70 % at 20 Hz, and the extra logs don't move it.
- **miniPi loses data at 460800.** With the receiver at 460800, about 20 % of the bytes never arrived: most binary frames failed the CRC, and `CONFIG` text came back with pieces missing. Raw `cat` of the port lost the same, so the script isn't the cause. The kernel log shows `dwc_otg_hcd_urb_dequeue: Timed out waiting for FSM NP transfer`, which points at miniPi's USB host or the CH340 at that rate. At 115200 nothing was lost, so the E6 and rate figures above were taken with COM3 set to 115200 without `SAVECONFIG`, then `RESET` back to the saved 460800. The Pico uses COM1 over its UART, so this doesn't affect the firmware. A PC on the USB-C port at 460800 hasn't been checked.

## Bench results (2026-11-12, UM982 on `3 6`: navigation rate)
Same setup (master antenna only, on the sky; slave antenna not connected). The script set `CONFIG SIGNALGROUP 3 6`, set COM3 to 115200 without `SAVECONFIG`, waited 150 s, then ran each log set for 60 s. At the end it sent `CONFIG SIGNALGROUP 7 0`, and the receiver came back on its saved state (`7 0`, all ports at 460800). CRC errors: 0 in every row. Solution `SINGLE` throughout, no RTCM.

| Logs on COM3 | Rate | Epoch spacing | Receiver CPU idle |
|---|---|---|---|
| `BESTNAVB 0.1` | 9.85 Hz | 100 ms, plus one 1 s gap | 83 % |
| `BESTNAVB 0.05` | 19.7 Hz | 50 ms, plus one 1 s gap | 71 % |
| `BESTNAVB 0.02` | refused: `Period 0.02 is not supported for this log message!` | — | — |
| `BESTNAVB 0.05`, `STADOPB 1`, `HWSTATUSB 1` (target, UM982 single) | 20.0 Hz | 50 ms, all | 71 % |
| the same plus `UNIHEADINGB 0.05` (target, UM982 dual) | 19.7 Hz | 50 ms, plus one 1 s gap | 66 % |
| the same plus `OBSVMB 1` | 20.0 Hz | 50 ms, all | 66 % |

- **20 Hz is the maximum on `3 6` too**, the same as `7 0`. The manual's "under specific log requests" (Table 4-61) doesn't limit the target log set.
- **UNIHEADINGB keeps pace:** 1177 frames against 1177 BESTNAVB frames in the same 60 s, for about 5 % more receiver CPU. Without ANT2 these were empty heading solutions, so the cost with a real heading is still open.
- **The 1 s gap appears here as well:** one missing second in about half the runs, independent of the log set and the signal group. Later traced to a start-up effect (bench results 2026-11-12, UM980 gap capture).

## Bench results (2026-11-12, UM980 on SG 2: navigation rate)
UM980 module, R4.10Build25621, on miniPi over its USB-C port (COM3, `/dev/ttyUSB0`, 115200), antenna indoors (the receiver still had a `SINGLE` fix in every epoch, so the rates hold). Before the test its configuration was saved in [docs/receiver-configs/um980-as-received-2026-11-12.md](../docs/receiver-configs/um980-as-received-2026-11-12.md): `SIGNALGROUP 2`, `MODE ROVER SURVEY`, all ports at 115200 and five NMEA logs on COM3. The script sent `UNLOG COM3` (not saved), ran each log set for 60 s, then sent `RESET`; the receiver came back with its saved config and logs. CRC errors: 0 in every row. Solution `SINGLE` throughout, no RTCM.

| Logs on COM3 | Rate | Epoch spacing | Receiver CPU idle |
|---|---|---|---|
| `BESTNAVB 0.1` | 9.85 Hz | 100 ms, plus one 1 s gap | 87 % |
| `BESTNAVB 0.05` | 19.7 Hz | 50 ms, plus one 1 s gap | 78 % |
| `BESTNAVB 0.02` | refused: `Period 0.02 is not supported for this log message!` | — | — |
| `BESTNAVB 0.05`, `STADOPB 1`, `HWSTATUSB 1` (target) | 20.0 Hz | 50 ms, all | 78 % |
| the same plus `OBSVMB 1` | 19.7 Hz | 50 ms, plus one 1 s gap | 77 % |
| `BESTNAVB 0.02`, `STADOPB 1`, `HWSTATUSB 1` | BESTNAVB refused; the other two ran | — | — |

- **20 Hz is the maximum on SG 2**, and the target log set reaches it. For 50 Hz on SG 8, see the next section.
- **More headroom than the UM982:** about 78 % CPU idle at 20 Hz, against about 70 % on the UM982 (`3 6` and `7 0`).
- **The 1 s gap appears on the UM980 too**, with the same pattern as on the UM982. It turned out to be a start-up effect, not a loss (bench results 2026-11-12, UM980 gap capture).

## Bench results (2026-11-12, UM980 on SG 8: 50 Hz)
Same UM980 and setup (115200, antenna indoors). The script sent `CONFIG SIGNALGROUP 8` (it rebooted in about 10 s), `UNLOG COM3`, waited 150 s, recorded 60 s of `OBSVMB COM3 1`, then ran each log set for 60 s. At the end it sent `CONFIG SIGNALGROUP 2`; the receiver rebooted back to its saved state (SG 2, the five NMEA logs, `MODE ROVER SURVEY`). CRC errors: 0 in every row, so 115200 is enough for 50 Hz BESTNAVB. Solution `SINGLE` throughout, no RTCM.

| Logs on COM3 | Rate | Epoch spacing | Receiver CPU idle |
|---|---|---|---|
| `BESTNAVB 0.05` | 20.0 Hz | 50 ms, all | 79 % |
| `BESTNAVB 0.02` | 50.0 Hz | 20 ms, all (2944 frames) | 54 % |
| `BESTNAVB 0.02`, `STADOPB 1`, `HWSTATUSB 1` | 49.2 Hz | 20 ms, plus one 1 s gap | 54 % |

- **SG 8 accepts the `0.02` period that SG 2 refuses**, as the manual says (Table 4-61).
- **50 Hz costs much more receiver CPU:** idle drops from about 79 % at 20 Hz to about 54 %. At 20 Hz, SG 8 costs the same as SG 2.
- **The 1 s gap shows up at 50 Hz too** (about 50 epochs missing once), so it isn't tied to the 20 Hz rate.
- **Signals tracked on SG 8:** GPS L1C/A, L2C, L5; BDS B1I, B3I, B1C, B2a; Galileo E1, E5a, E5b. **No GLONASS, BDS B2b or Galileo E6**, which matches Table 4-60. With the antenna indoors (about 14 satellites at 30–38 dB-Hz), the counts can't be compared with the UM982 sky test, only which signals appear.
- **For this project:** the firmware runs at 20 Hz, which SG 2 already reaches with GLONASS, so SG 2 stays the UM980 target. SG 8 is only worth it if 50 Hz output is ever wanted, at the cost of GLONASS.

## Bench results (2026-11-12, UM980 gap capture: the 1 s BESTNAVB gap)
Same UM980 (R4.10Build25621, SG 2) on miniPi over COM3 at 115200, antenna indoors. The script sent `UNLOG COM3` (not saved), then `BESTNAVB COM3 0.05`, `STADOPB COM3 1` and `HWSTATUSB COM3 1`, and recorded every byte read for 600 s with a host timestamp per read. At the end it sent `RESET`; the receiver came back with its saved config and the five NMEA logs.

| Item | Result |
|---|---|
| Bytes and frames | 1 875 164 B; 11 976 BESTNAVB, 600 STADOPB, 600 HWSTATUSB |
| CRC errors, bytes outside frames | 0 and 0. No `dwc_otg` warnings in dmesg during the capture |
| BESTNAVB gaps | 1, in the first second: one frame at ToW 419975.000, the next at 419976.000, then 50 ms spacing for the remaining 599 s |
| Host side | the only read silence over 40 ms is the same 0.97 s at the start |
| Receiver CPU idle | 75.8 % mean, 75 % minimum |
| Solution | `SOL_COMPUTED` / `SINGLE` in every epoch; 23–24 satellites tracked, 15–19 in the solution, no epoch with 0 |
| STADOPB | HDOP 0.93–1.19 (fifth float), no 9999 values |
| HWSTATUS field 1 | 59 928 → 61 132 (1-minute means), range 58 620 to 62 177 |

- **The 1 s gap is a start-up effect, not a loss.** After the log commands, the receiver sends one BESTNAVB on the next whole second, pauses until the following whole second, and only then runs at 20 Hz. The STADOPB and HWSTATUSB frames of that second arrive in between. After that, no epoch was missing in 10 min, and neither the receiver nor the USB link dropped anything.
- **Why the 60 s tests showed it in about half the runs:** their timing started right after the log commands, so the start-up pause fell inside the measurement whenever the first frame arrived after the input flush. The UM982 runs used the same script, so the same cause is very likely there; not re-checked on the UM982.
- **For the firmware:** a 1 s gap right after provisioning or after `RESET` is expected. The "BESTNAVB at 20 Hz" checks (Verification 2 and 4) should start counting after the first two seconds of output. In steady state, a missing epoch is a real fault worth counting in the diagnostics.
- **HWSTATUS field 1** read about 60 000 on a receiver that had been on for about an hour and rose by about 1.2 over 10 min. That fits °C × 1000 (about 60 °C), as the AiO README deduces. A cold-start reading and a thermometer comparison are still needed to confirm it.

## Bench results (2026-11-12, UM980 replies)
Same UM980 (R4.10Build25621) on miniPi over COM3 at 115200, with its five 1 Hz NMEA logs running. Only read-only commands and commands the receiver refused were sent; `UNILOGLIST` afterwards showed the logs unchanged. Every reply is one `$command,<cmd as sent>,…*cs` line:

| Sent | Reply after `$command,<cmd>,` | Delay |
|---|---|---|
| `VERSIONA COM3` | `response: OK`, then the `#VERSIONA` log | 196 ms |
| `versiona com3` | `response: OK`, then `#VERSIONA`: commands aren't case-sensitive, and the echo keeps the case as sent | 156 ms |
| `VERSIONA COM3 ONCE` | `response: PARSING FAILED GRAMMAR ERROR,ONCE` | 157 ms |
| `FOOBAR` | `response: PARSING FAILED NO MATCHING FUNC  FOOBAR` (two spaces, no comma) | 152 ms |
| `BESTNAVB COM3 0.02` | `response: PARSING FAILED FIELD OUT OF RANGE,Period 0.02 is not supported for this log message!` | 149 ms |
| `BESTNAVB COM9 1` | `response can't found device (null)`: no colon after `response` | 145 ms |
| `CONFIG COM9 115200` | `response: PARSING FAILED MISSING FIELD,` | 143 ms |
| `CONFIG COM3 123456` | `response: PARSING FAILED GRAMMAR ERROR,123456` (an unsupported baud is refused, and the port stays as it was) | 140 ms |
| `UNLOG COM3 GPZZZ` | `response: PARSING FAILED GRAMMAR ERROR,GPZZZ` | 138 ms |
| `CONFIG` | `response: OK`, then 19 `$CONFIG,…` lines | 134 ms |
| `MODE` | `response: OK`, then `#MODE,…;MODE ROVER SURVEY,` | 133 ms |

- **OK and GRAMMAR ERROR match the UM982.** The other forms are new; the firmware only needs to tell `response: OK` from anything else, and it does.
- **The echo repeats the command as sent**, so the firmware could check that a reply belongs to the command it is waiting for. It doesn't check that yet. A late reply to an earlier command could be taken for the current one; with replies in about 150 ms and a 1 s wait, that is unlikely.
- **Replies take 133–196 ms** at 115200 with NMEA running, well inside the firmware's 1 s wait. `SAVECONFIG` and the reply delay at 460800 on COM1 are still to be measured.

## Bench results (2026-11-12, UM980 CONFIG listing)
Same UM980 (R4.10Build25621, SG 2) on miniPi over COM3 at 115200. Each command below was sent without `SAVECONFIG`, then `CONFIG` was read and compared with the line before. At the end, `RESET` brought back the saved state: the same 19 `$CONFIG` lines as at the start (the [as-received config](../docs/receiver-configs/um980-as-received-2026-11-12.md)), SG 2 and the five NMEA logs.

| Sent | Reply | `CONFIG` afterwards |
|---|---|---|
| (start) | — | 19 lines, no PSRVELDRPOS, no PVTALG |
| `CONFIG PSRVELDRPOS DISABLE` | OK | `$CONFIG,PSRVELDRPOS,CONFIG PSRVELDRPOS DISABLE` added |
| `CONFIG PSRVELDRPOS ENABLE` | OK | the line changes to `ENABLE` |
| `CONFIG PSRVELDRPOS DISABLE` | OK | back to `DISABLE` |
| `CONFIG PVTALG MULTI` | OK | `$CONFIG,PVTALG,CONFIG PVTALG MULTI` added |
| `CONFIG PVTALG SINGLE` | OK | the line changes to `SINGLE` |
| `CONFIG PVTALG MULTI` | OK | back to `MULTI` |
| `RESET` | OK | 19 lines, identical to the start |

- **`CONFIG` lists an item once it has been set, with any value, including the default.** An item never set since the last load doesn't appear. So "not listed" means "not set", not "set to the default".
- **The new lines come in the middle of the reply**, after `DGPS` and before `RTCMB1CB2A`. `COM1`, `COM2` and `COM3` stay at the end, so `$CONFIG,COM3` is still the last line. The firmware ends the reply after 300 ms of silence, so it doesn't depend on this order.
- **For the firmware:** on a UM980 that has been provisioned, `PSRVELDRPOS DISABLE` would be listed, so it could become a required fast-path item like PVTALG. The line survives `SAVECONFIG` and a power cycle (next section). It stays optional for now, as in `firmware/core/drivers/um980/um980_cfg.c`, until the UM982 has been checked.

## Bench results (2026-11-12, UM980 SAVECONFIG persistence)
Same UM980 on miniPi over COM3 at 115200. Starting from the saved as-received state (19 `$CONFIG` lines, neither item listed), the script sent `CONFIG PSRVELDRPOS DISABLE`, `CONFIG PVTALG MULTI` and `SAVECONFIG`, then `RESET`. After that, the module's USB-C cable was unplugged for about 5 s and plugged back in (a real power cycle: the module has no other supply).

| Step | `CONFIG` |
|---|---|
| Before | 19 lines, neither listed |
| After `SAVECONFIG` (OK after 249 ms) | 21 lines: `PSRVELDRPOS DISABLE` and `PVTALG MULTI` |
| After `RESET` | the same 21 lines |
| After the power cycle | the same 21 lines |

The five NMEA logs and every other line were unchanged at each step.

- **Saved items stay listed** after `RESET` and a power cycle, so the fast-path check sees on every boot what provisioning set.
- **`SAVECONFIG` answers in about 250 ms** on the UM980 (one measurement, 115200, nothing else queued). The firmware's 10 s wait leaves plenty of margin.
- **The module's saved state now differs from the [as-received config](../docs/receiver-configs/um980-as-received-2026-11-12.md)** by these two lines. Both are target values. `PVTALG MULTI` is a real change: the UM980 default is AUTO (§4.35). To go back exactly, `FRESET` and the restore commands in that file.

## Bench results (2026-11-13, UM980 PPSSTATUS)
Same UM980 (R4.10Build25621, SG 2) on miniPi over COM3 at 115200, antenna indoors. Its saved PPS setting was already on (`CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0`, from the [as-received config](../docs/receiver-configs/um980-as-received-2026-11-12.md)), so nothing was configured. The script sent `UNLOG COM3` (not saved), one `PPSSTATUSA COM3`, then `PPSSTATUSB COM3 1` and `BESTNAVB COM3 1`, recorded 120 s, and sent `RESET`. Afterwards `UNILOGLIST` showed the five saved NMEA logs again.

| Item | Result |
|---|---|
| Accepted | `PPSSTATUSA COM3` and `PPSSTATUSB COM3 1`, both `response: OK`. The UM980 outputs it, as §7.5.82 lists |
| Frames | 120 PPSSTATUSB and 120 BESTNAVB, 0 CRC errors. Binary body 60 bytes, matching Table 7-152 |
| Status | **3 (better than 100 ns) in all 120 s** |
| Pulse phase error | −6 to +6 ns, mean −0.6 ns |
| PPS time | week 2444 and ms on the whole second, 1 s before the frame's header time (the frame reports the previous pulse) |
| offsetTime | 6 284 266 to 6 308 933 (× 0.01 ns, so about 62.8–63.1 µs), drifting by about 0.25 µs over 2 min |
| ConfigInfo | `0x03E80020`: interval 1000 ms (bits 31:16), Enable1 (bit 3 = 0), rising edge (bit 4 = 0), GnssRef 1 (bits 7:5) |
| TimeEstErr | −7 to +7 |
| Solution | BESTNAVB `SOL_COMPUTED` / `SINGLE` (type 16) in every epoch, no RTCM |

- **PPSSTATUS works on the UM980** and reads status 3 with a single fix indoors, so status 3 doesn't need RTK.
- **Still open:** what it reports before the first fix and in the 30 s after the antenna is pulled (the holdover), and the same check on the UM982. Both need someone at the bench to plug and unplug the antenna.
- Script: `~/pico/ppsstatus.py` on miniPi (the `sgtest2.py` helpers, `termios`), output in `~/pico/ppsstatus.log`.

## Bench results (2026-11-13, UM980 SPOOFINFO)
Same UM980 (R4.10Build25621, SG 2) on miniPi over COM3 at 115200, antenna indoors. The script read `CONFIG`, sent `UNLOG COM3` (not saved) and one `SPOOFINFOA COM3`, then recorded `SPOOFINFOB COM3 1` and `BESTNAVB COM3 1` for 60 s with the saved setting. It then sent `CONFIG ANTISPOOF ENABLE` (not saved), recorded another 60 s, and sent `RESET`. Afterwards `CONFIG` showed the 21 saved lines again and `UNILOGLIST` the five NMEA logs.

| Item | Saved setting (no ANTISPOOF line) | After `CONFIG ANTISPOOF ENABLE` |
|---|---|---|
| `CONFIG` | 21 lines, `ANTIJAM AUTO`, no ANTISPOOF line | 22 lines: `$CONFIG,ANTISPOOF,CONFIG ANTISPOOF ENABLE 1` added |
| SPOOFINFOB | 60 frames, 0 CRC errors, body 136 bytes (Table 7-163) | the same |
| Contents | spoofing flag 0, position type 16 (`SINGLE`), every mask 0, every frame | the same |
| BESTNAVB | `SOL_COMPUTED` / `SINGLE` in every epoch | the same |

- **The UM980 outputs SPOOFINFO**, although §7.5.93 lists only the UM982, and it does so with anti-spoofing off as well as on.
- **The second field is the position type**, as the manual's example shows (`SINGLE` in ASCII, 16 in binary), not the number of tracked satellites the table describes.
- **`CONFIG` lists the setting as `ANTISPOOF ENABLE 1`**, with a trailing parameter the manual doesn't document. The fast-path check would have to match that form if the setting is ever added to the target table.
- **Not tested:** whether the receiver flags anything. Nothing was flagged in either run, which is expected indoors with no spoofer. With the flag and every mask at 0 in both runs, the frames don't show whether detection works with ANTISPOOF off or on; that needs an outdoor test or a spoofer.
- Script: `~/pico/spoofinfo.py` on miniPi, output in `~/pico/spoofinfo.log`.

## Bench results (2026-11-14, UM980 provisioned by the Pico over a network bridge)
Same UM980 (R4.10Build25621) on miniPi's USB, the Pico 2 W on dietpi. `firmware/tools/um980_tcp_relay.py` on miniPi passes COM3 to TCP. `firmware/tools/um980_bridge.py` on dietpi feeds it to the Pico's UART1 through the Debug Probe's UART. The bridge swaps COM1 and COM3 in both directions, keeps the receiver's COM3 at 115200 while the Pico sees 460800, and follows the Pico's baud changes. There is no PPS wire.
- **Two driver bugs found and fixed:** VERSIONB carries only `25621` as the version (the build was read as 0, so the receiver was treated as unsupported), and UNILOGLIST entries contain a tab (the line reader dropped them, so the log check never passed). Both are in "Identify" and "Reference: UM98x replies and timings".
- **With both fixed:** the Pico provisioned the receiver (FRESET … SAVECONFIG, RESET). After the restart it found the receiver at 460800 and reported "configuration already matches, nothing written", then ran at 20 Hz BESTNAVB with 0 CRC errors and a single fix.
- **Left on the receiver:** the swapped saved config (logs on COM3, COM3 at 115200, COM1/COM2 at 460800). `UNLOG COM3` + `SAVECONFIG`, or `FRESET`, undoes it.

## Bench results (2026-11-18/20, UM980 RTK settings rotation)
The run from "Bench procedure: rejecting bad RTK fixes" above: UM980 R4.10Build25621 on miniPi over COM3 at 115200, antenna indoors, RTCM from rtkbase, 47 blocks of 45 min from 2026-11-18 20:22 to 2026-11-20 07:30 (`~/rtktest/runs/20261118_2021` on miniPi, per-block figures in `blocks.csv` there). RTCM: 0 bad frames, no drops, longest gap 7.6 s; 0 CRC errors in the logged lines.

**Reference:** the antenna measured 3 m east and 1 m down from the rtkbase antenna (tape, so good to some decimetres; estimate, not yet checked), from the base's 1006 position: 58.093670630° N, 12.916778804° E, 147.205 m ellipsoidal. The rover's RTK fixes are relative to those same base coordinates, so the datum doesn't matter. The median of all fixed epochs is 0.70 m east, 0.26 m south and 0.26 m below it. Wrong fix here means an episode more than 0.5 m off (looser than the procedure's 0.2 / 0.3 m, for the tape offset).

`python3 rtk_settings_analyze.py runs/20261118_2021 --ref 58.093670630,12.916778804,147.205 --wrong-h 0.5 --wrong-v 0.5 --blocks`:

| Setting | Blocks | Hours | Fixed % | Wrong-fix min (of fixed) | Jumps > 0.3 m per h | Fixed error < 3 sd | Fixed error p95 | Float error p95 | Median sats used |
|---|---|---|---|---|---|---|---|---|---|
| `base` (`3 1`, 5°) | 7 | 5.25 | 49.0 | 152 (99 %) | 19.4 | 0 % | 6.8 m | 6.3 m | 17 |
| `adr3` (`3 3`) | 7 | 5.25 | 53.9 | 170 (100 %) | 10.1 | 0 % | 7.1 m | 7.1 m | 17 |
| `rel4` (`4 1`) | 6 | 4.50 | 46.2 | 112 (90 %) | 7.6 | 0 % | 7.6 m | 7.7 m | 17 |
| `mmpl` (MMPL 1) | 6 | 4.50 | 46.1 | 124 (100 %) | 8.0 | 0 % | 3.6 m | 3.6 m | 17 |
| `cn0` (CN0THD 1) | 7 | 5.25 | 63.4 | 200 (100 %) | 11.0 | 1.5 % | 6.7 m | 6.8 m | 18 |
| `mask15` (15°) | 7 | 5.25 | 37.5 | 118 (100 %) | 15.0 | 0 % | 13.4 m | 3.3 m | 15 |
| `strict` (all) | 7 | 5.09 | 59.0 | 180 (100 %) | 8.1 | 0 % | 6.9 m | 3.2 m | 16 |

- **Indoors, nearly every fix is wrong, whatever the setting.** All but a few minutes of the fixed time sits more than 0.5 m from the antenna, and the fixed positions spread over several metres (after 34 blocks, in 1 m bins, the biggest group held only 22 % of fixed epochs, most of them 1–5 m low). The wrong-fix counts lean on the tape offset, but the p95 errors of 3.6–13 m and the sd test don't: the receiver reports a few cm while it is metres off, and its sd covers the error in at most 1.5 % of fixed epochs. Float epochs are honest about 45–70 % of the time.
- **The fixed share varies far more between blocks of one setting (2–86 %) than between settings.** Settings that fix more often (`cn0`, `strict`) just give more wrong fixes; `mask15` fixes least and is no more right.
- **`mmpl` is the least bad:** the smallest p95 error (3.6 m against 6.8 m for `base`) and less than half the jumps. `rel4` and `strict` also halve the jumps. None makes a fix trustworthy indoors.
- **`CONFIG RTK RESET` doesn't reliably drop a fix:** 27 of 47 blocks were already fixed at their first epoch, so the time to first fix figures don't mean much. A clean restart needs something stronger (for example `CONFIG RTK DISABLE` then `CONFIG RTK USER_DEFAULTS`, not tried).
- **Decision:** by the procedure's rule (a setting must remove most wrong fixes) none qualifies. `CONFIG RTK MMPL 1` was added to the target configuration anyway on 2026-11-20 (the user's call), as the least bad with no cost seen: see the target table. With this sky view the receiver's own sd can't flag a bad fix, so rejecting them falls to INSLIB (the open INSLIB question in `TODO.md`). `mmpl`, `rel4` and `base` are worth comparing once more outdoors with a partial sky view (trees, a building edge), where a correct fix exists and the fix rate matters.

## Bench results (2026-12-06, UM982 single antenna outside)
UM982 R4.10Build18975 on miniPi's USB (COM3 at 115200), the Starf triple-band antenna outside the west window (about half the sky), RTCM from the base, the target configuration (signal group `3 6`; `MODE ROVER SURVEY`, `PVTALG MULTI`, `PSRVELDRPOS DISABLE`, `RTK MMPL 1` in RAM), 5 min per run from a `RESET`, logged with `firmware/tools/um98x_sky.py`. 10 Hz: fixed 10.2 s after the reboot, 100 % fixed after, sd 0.2 / 0.3 / 0.6 cm N / E / U from 30 s on. 20 Hz: no lost epochs, fixed after 4.2 s, sd 0.3 / 0.2 / 0.8 cm. The first fix at 10 Hz was 2.3 m off for 7 s, with a 65–80 cm sigma, then right. 29 satellites used, 25 of them on two or more bands; BeiDou on B1I, B1C and B3I, Galileo on E1, E5a, E5b and E6. Found saved with signal group `4 5` and `MODE ROVER UAV` (an earlier test); left on `3 6`. The full tables and the comparison with the F9P on the same antenna are in [docs/gnss.md](../docs/gnss.md#results-so-far).

## Bench results (2026-12-06, UM982 provisioned by the Pico over UART1)
The same UM982 (Build18975) wired to the Pico 2 W on flow: COM1 to UART1 (GP4 / GP5), PPS to GP6, firmware with the GNGSV fix (`32960bc`). The bridge test on miniPi before it couldn't finish: miniPi's USB hub lost 7–10 % of the receiver's frames once the Debug Probe and RTCM shared it, so the check kept failing on garbled lines. It did find the GNGSV bug: with `NMEAVERSION V410` the receiver lists `GPGSV COM1 1` as `GNGSV`, and the check rejected it after every `SAVECONFIG`.
- **Wiring faults seen first:** the Debug Probe's UART still on GP4 / GP5, and then the Pico on COM2: the driver's `CONFIG COM2 460800` switched its own port, so the reply was lost and provisioning failed twice. Wired to COM1, everything below.
- **From a factory reset** (found at 115200): `FRESET`, signal group, the commands, the baud rates, the logs, `SAVECONFIG`, `RESET`; found again at 460800, check passed, rate proved, then Run at 20 Hz with 0 CRC errors and PPS every second.
- **Reboot with the receiver provisioned:** "configuration already matches, nothing written", Run at 20 Hz. The first search pass missed the receiver while it streamed `BESTNAVB` at 20 Hz; the next found it (about 10 s more).
- **RTCM** from the base into the Pico's USB (source `usb`): 1043 frames in 2 min, all forwarded to COM1, none refused; float after 20 s, RTK fixed after about 75 s, the antenna outside the west window.

## Bench results (2026-12-06, UM982 on UART1: PPS time tags and a static log)
The setup above (UM982 on UART1 with PPS, Pico on flow, antenna outside the west window, the TM210 on the desk, not fixed to the antenna), RTCM into the Pico's USB, 25 min `log on` recorded with `field_log.py` (`~/gnsslog/um982_static.bin` on flow; 0 CRC errors, 0 dropped).
- **Rate and tags:** 29 999 `BESTNAVB` epochs in 1500 s, every step 50 ms, no gaps (no 1 s gap as on the UM980 over USB), all of them time-tagged from the PPS. The tag steps match the GPS time steps to 0.9 µs sd (worst 21 µs).
- **PPS:** 1500 edges, none missing; edge to edge 999 996 µs median, sd 1.9 µs; the Pico clock −3.6 ppm against GPS, residual sd 6.6 µs (max 28 µs) about a straight line.
- **Latency** (arrival of the epoch's last byte minus its validity time): median 18.2 ms, p95 21.5 ms, max 67 ms.
- **A wrong fix with a centimetre sigma:** for the first 327 s the receiver reported RTK fixed (type 50, 23 satellites, sd 1.8 cm horizontal) about 6–7 m from the true position (N +5.0, E −3.5, U +3.9 m), drifting some 13 cm, then jumped 7.3 m to the right fix in one epoch and held it. The fix had been reached in the RTCM test before the log; unlike the wrong first fix in the morning's runs (65–80 cm sigma) nothing in `BESTNAVB` flagged it.
- **After it, the receiver:** sd N / E / U 0.30 / 0.55 / 0.96 cm, p95 0.6 / 0.9 / 1.8 cm.
- **INSLIB** (mode 3 throughout): roll and pitch sd 0.04 / 0.05°, yaw unobservable at rest (sd 30°). It didn't take the 7 m jump at once: height came down within about 15 s, but horizontally it crept at about 5 cm/s and reached the receiver about 150 s later (east in 50 s, north by 480 s). Settled, it held 0.2 cm sd horizontally within 0.5 cm of the receiver, but its ellipsoidal height sat about 30 cm below the receiver's (about 25 cm before the jump too) after a 6 min drift from +36 cm. The antenna lever arm is 0, so that isn't the cause.
- **The height bias is the height source:** the Pico had the web setting `height_src` saved as `baro` (the INS on the barometric height, the GNSS height correcting an offset once a second; the pole's default is GNSS). `inslib_replay` of this log with simulated ideal RTK at the median fixed position, per 150 s: `--height gnss` within −0.2 to +0.5 cm of the truth (sd about 1 cm); `--height baro` 30–37 cm low (sd about 4 cm) from 150 s on. The barometric-to-GNSS offset rose about 1.5 m in the 25 min (pressure drift indoors). The offset filter's random walk was the default (`offset_rw_mps` 0, INSLIB's 0.3 m/√s); lower values gave −23 cm (0.001), −11 cm (0.003) and −7 cm (0.01, sd 5 cm), so it isn't simply the offset lagging the drift, and the mechanism is still open. `height_src` set to `gnss` on the Pico the same day. The replay also showed the magnetometer on the desk 47 % off the WMM field, which explains the yaw. The slow horizontal catch-up isn't tested by the replay (its GNSS is simulated, not the logged fixes).

## Bench results (2026-12-12, UM982 on flow: new config items, E6-HAS, MMPL combinations)
UM982 R4.10Build18975, single antenna on `3 6` (slave not connected), antenna indoors, provisioned earlier by the Pico on UART1 (Pico firmware before these items). Commands over COM3 (USB-C, CH340, 460800) from flow, in RAM only; the rotation's closing `RESET` reloaded the saved configuration, so the receiver is left as the Pico provisioned it.

**Starting state:** `CONFIG` listed `RTK TIMEOUT 600` (not the UM980's 60), `RTK MMPL 1`, `RTK RELIABILITY 3 1`, `PPP TIMEOUT 120`, and no SBAS, SMOOTH or RTKASITPPP line.

**New target items:** `CONFIG RTK TIMEOUT 30`, `CONFIG SMOOTH RTKHEIGHT 0` and `CONFIG SBAS DISABLE` each gave `response: OK`, and `CONFIG` then listed `RTK TIMEOUT 30`, `SMOOTH RTKHEIGHT 0` and `SBAS DISABLE`. That fits the driver: RTK TIMEOUT required (always listed), SMOOTH and SBAS optional (listed only once set).

**E6-HAS and RTK-assisted PPP:** `CONFIG RTKASITPPP ENABLE` and `DISABLE`, `CONFIG PPP ENABLE E6-HAS`, `CONFIG PPP ENABLE E6-HAS ONLY` and `CONFIG PPP ENABLE AUTO` all gave OK on `3 6`. `CONFIG` lists `PPP ENABLE E6-HAS` (or `AUTO`, `DISABLE`) and `RTKASITPPP ENABLE|DISABLE` once set. Whether HAS corrections are actually received and used wasn't checked (antenna indoors). Left at `PPP DISABLE`, `RTKASITPPP ENABLE` before the rotation.

**10 min rotation, `mmpl_cn0` and `mmpl_rel4`:** `rtk_settings_test.py --baud 460800 --block-min 2.5 --blocks 4 --configs mmpl_cn0,mmpl_rel4` (`~/rtktest/runs/20261212_0903` on flow), RTCM from rock, 0 bad frames, longest gap 1.2 s. No surveyed point for this antenna, so the reference is the median of the run's fixed epochs (`rtk_settings_analyze.py --wrong-h 0.5 --wrong-v 0.5`, no `--ref`).

| Setting | Blocks | Fixed % per block | Fixed % | Wrong fixes | Jumps > 0.3 m per h | Fixed error < 3 sd | Fixed p95 | Float p95 | Median sats used |
|---|---|---|---|---|---|---|---|---|---|
| `mmpl_cn0` (`3 1`, CN0THD 1, MMPL 1) | 2 | 71.5, 24.8 | 48.1 | 1 (0.6 min, up to 10.8 m) | 24 | 72 % | 2.4 m | 2.5 m | 19 |
| `mmpl_rel4` (`4 1`, MMPL 1) | 2 | 93.2, 0.0 | 46.6 | 1 (1.3 min, up to 10.9 m) | 12 | 46 % | 2.4 m | 2.4 m | 19 |

- **Too short to separate the two:** 5 min each, and the fixed share swings from 0 to 93 % between blocks of the same setting, as indoors on the UM980. Two of four blocks started already fixed (`CONFIG RTK RESET` again didn't clear the fix). Both had a wrong fix about 11 m off within 5 min.
- Indoors the fixed positions spread over metres here too (p95 2.4 m), so this only shows that both combinations run on the UM982 with all commands accepted; the comparison belongs in the outdoor procedure above.

**Provisioned by the Pico with the new target** (firmware `23d5898`, flashed over SWD from flow): the boot check found `RTK TIMEOUT 600` and provisioned. After `FRESET` the receiver listed `RTK TIMEOUT 600`, `PPS ENABLE GPS POSITIVE 500000 1000 0 0` and all ports at 115200, so 600 s is the UM982's factory default. Every command got `response: OK` (`RTK TIMEOUT 30`, `SMOOTH RTKHEIGHT 0` and `SBAS DISABLE` included). After `SAVECONFIG` and `RESET` the check matched with `RTK TIMEOUT 30`, `SMOOTH RTKHEIGHT 0` and `SBAS DISABLE` listed, the rate proof passed ("provisioned and saved, BESTNAVB at 20 Hz") and the driver went to Run at 20 Hz with 0 CRC errors.

**Provisioned again with the required SMOOTH / SBAS / PPP items** (firmware `dc13d8a`, flashed over SWD from flow; receiver restarted with `RESET` first so it reloaded its saved configuration): the check reported `CONFIG differs (items seen 0xf7f, want 0xfe5f)`, the four items missing from the saved state being `PPP ENABLE E6-HAS`, `PPP DATUM PPPORIGINAL`, `PPP CONVERGE 10 20` and `SMOOTH HEADING 0 0`. Provisioning ran from `FRESET`; every command got `response: OK`, the new ones included; `SAVECONFIG`, the check after the restart and the 20 Hz rate proof passed ("provisioned and saved, BESTNAVB at 20 Hz"), Run at 20 Hz with 0 CRC errors. After another `RESET` the receiver still listed `RTK TIMEOUT 30`, `SMOOTH RTKHEIGHT 0`, `SMOOTH HEADING 0 0`, `SBAS DISABLE`, `PPP ENABLE E6-HAS`, `PPP CONVERGE 10 20` and `PPP DATUM PPPORIGINAL`, so the save holds.

## Bench results (2026-12-13, UM982 on flow: raw observation rate on COM3)
Same module (UM982, R4.10Build18975, `SIGNALGROUP 3 6`) on flow's bench, measured on its USB-C port (COM3, CH340, `/dev/ttyUSB0`) with the Pico still on COM1. `3 6` is the only group in which both antennas track with all four constellations and Galileo E6 (`7 0` tracks more master signals but turns the slave off). The script sent `UNLOG COM3` and the raw logs on COM3 only, in RAM, waited 3 s, then decoded 20 s of binary frames (CRC-32 checked), counting frames, bytes, observations per epoch, header time gaps and the header's CPU idle byte. Nothing was saved; at the end COM3 was back at 460800 with no logs.

**Only the master antenna was measured.** ANT1 tracked 84–89 signals per epoch (indoor bench antenna). `ANTENNAA` reported both feeds `WORK`, but OBSVHB / OBSVHCMPB held 0 observations throughout and BESTNAVH / UNIHEADING read `INSUFFICIENT_OBS`, so ANT2 had no usable sky view. The slave logs still came out at the asked rate as empty 32 B frames.

| Logs on COM3 | Baud | Delivered | Bytes/s | Notes |
|---|---|---|---|---|
| `OBSVMB` + `OBSVHB` 1 Hz | 460800 | 1.0 Hz | 3.6 kB/s | 89 obs, ~3.6 kB per OBSVM frame (24 + 4 + 40 × n + 4 B) |
| same, 0.2 (5 Hz) | 460800 | 5.0 Hz | 18.0 kB/s | 200 ms gaps only |
| same, 0.1 (10 Hz) | 460800 | 10.0 Hz | 35.5 kB/s | 100 ms gaps only, CPU idle 17–46 % |
| same, 0.05 (20 Hz) | 460800 | **11.9 Hz** | 41.9 kB/s | accepted, but the port is full: 50 / 100 / 150 / 250 ms gaps |
| `OBSVMCMPB` + `OBSVHCMPB` 0.1 | 460800 | 10.0 Hz | 21.1 kB/s | ~2.05 kB per frame (24 B records), CPU idle 46–52 % |
| same, 0.05 (20 Hz) | 460800 | **20.0 Hz** | 41.6 kB/s | 50 ms gaps only, 0 CRC errors; 90 % of the port |
| any raw log at 0.02 (50 Hz) | — | — | — | refused: `Period 0.02 is not supported for this log message` |
| `OBSVMB` / `OBSVMCMPB` 0.05 | 921600 (`CONFIG COM3`, RAM) | — | 39–66 kB/s arriving | nearly every large frame fails its CRC; only the 32 B frames pass |

- **The receiver gives raw observations up to 20 Hz**, not 50 Hz, on both antennas' logs, with 35–50 % CPU idle left at 20 Hz on the master.
- **COM3 at 460800 is the bottleneck** (about 46 kB/s): full OBSVM fits up to 10 Hz, compressed OBSVMCMP up to 20 Hz, master antenna alone.
- **921600 is not usable on the USB-C port**: the receiver accepts it, but the CH340 link corrupts large frames. The UART pins (COM1 / COM2) at 921600 are not tested.
- **Both antennas (estimate, not yet measured)**, assuming the slave tracks about as many signals as the master: full OBSVM + OBSVH about 7 kB per epoch, so about 5 Hz over COM3; compressed about 4.1 kB per epoch, so about 10 Hz (~41 kB/s). Dual raw at 20 Hz (~82 kB/s) doesn't fit any port at 460800. Repeat with ANT2 on the sky.
- **For the SD log's raw option** ([sd-card-logging.md](sd-card-logging.md), step 7): `OBSVMCMPB` at 10 Hz is about 21 kB/s; with BESTNAVB and UNIHEADINGB at 20 Hz (about 4.5 kB/s) that is about 55 % of COM1 at 460800 (estimate from the COM3 figures, not measured on COM1).

## Bench results (2026-12-24, UM982 second module: short test on a PC)
A second UM982 module on the PC through its USB port (CH340, Windows COM18, 115200), one antenna on ANT1, nothing on ANT2, no RTCM. Read-only queries, then `OBSVMB`, `OBSVHB` and `BESTNAVA` at 1 Hz for 45 s in RAM. The logs were stopped with `UNLOG` and nothing was saved.

- **Identity:** `"UM982","R4.10Build25623"`, dated 2026-06-24, product code `HRPT00-S10C-P`. Newer than the 18975 image in `docs/firmware/unicore/`.
- **The USB port is COM1 on this module, not COM3.** `VERSIONA COM1` arrived on USB; `VERSIONA COM2` and `VERSIONA COM3` didn't. Logs requested on COM3 were acknowledged with OK but never arrived on USB.
- **Connectors, from the seller's annotated photo (2026-12-25, not checked on the board; 50 × 32 mm):** USB-C = COM1 and 5 V. 6-pin connector = COM3, TTL: GND, EVE, PPS, TX3, RX3, 5V. 4-pin connector = COM2, TTL: GND, TX2, RX2, 5V. SMA J1 (next to the 4-pin connector) = main antenna, J3 (next to the 6-pin connector) = slave antenna. The photo gives no voltage for "TTL" and doesn't say whether TX / RX are named from the receiver's side.
- **No connector carries COM1**, so the driver, which used only COM1 until 2026-12-25, now finds the port it is on ("Find the port" under the boot sequence). The 6-pin connector (COM3) suits the Pico best: UART, PPS, 5 V and GND in one plug, and USB-C stays free for a PC. Not yet tried on this module. Tapping COM1 at the CH340 would put two drivers on COM1 RX.
- **Settings as found:** `SIGNALGROUP 4 5`, `MODE ROVER UAV`, `MASK 5.0`, all ports at 115200, no logs, `HEADING FIXLENGTH`, `HEADING RELIABILITY 3`, `RTK TIMEOUT 600`, `RTK RELIABILITY 3 1`, `PPP TIMEOUT 120`, `DGPS TIMEOUT 600`, `PPS ENABLE GPS POSITIVE 500000 1000 0 0`, `ANTENNA POWERON`, `ANTIJAM AUTO`. The signal group, mode and baud match the state after `FRESET` measured on 2026-11-12.
- **Hardware:** supplies 0.896–0.902, 1.008–1.014 and 1.816 V, inside the manual's ranges. HWSTATUS field 2 rose from 54 929 to 57 077 in about 2.5 min (55 to 57 °C if it is °C × 1000). `AGCA`: ANT1 37 / 54 / 46, ANT2 89 / 106 / 119 (L1 / L2 / L5).
- **Signals on ANT1, mean per epoch:** 19.2 satellites, 47.1 signals, 42.0 of them phase-locked. That is about half of what the first module tracked on `4 5` with a clear sky on 2026-11-12 (37–40 satellites, 89–96 signals). The antenna's sky view wasn't recorded, so this says nothing about the module's sensitivity.

| Signal | Per epoch | Phase-locked | Median C/N0 (dB-Hz) |
|---|---|---|---|
| GPS L1C/A | 6.0 | 4.2 | 31.7 |
| GPS L2P | 5.0 | 3.0 | 28.5 |
| GPS L5 | 3.0 | 2.1 | 32.6 |
| GLO G1 / G2 | 3.2 / 4.0 | 3.1 / 4.0 | 37.9 / 37.6 |
| GAL E1 | 5.2 | 5.2 | 37.6 |
| GAL E5a / E5b | 4.5 / 4.2 | 4.2 / 4.2 | 36.9 / 34.1 |
| BDS B1I / B3I | 4.0 / 4.0 | 4.0 / 4.0 | 37.4 / 31.6 |
| BDS B2a | 4.0 | 4.0 | 35.4 |

- **BDS B2a is tracked on `4 5`** here; the first module on build 18975 showed B2I and no B2a in that group.
- **ANT2:** `OBSVHB` had no satellites and `UNIHEADINGA` reported `INSUFFICIENT_OBS`, as expected with no antenna.
- **Position:** `SINGLE` in all 45 epochs, spread (max − min) 0.23 m north, 0.18 m east, 0.47 m in height. 0 CRC errors.
- **Not tested:** ANT2 and heading, RTK, rates above 1 Hz, PPS output, open sky.

## Reference: UM98x replies and timings
From the AgOpenWeb-HAT daemon (https://github.com/chriskinal/AgOpenWeb-HAT, `core/src/um98x.cpp` and `core/include/aow/um98x.h`, commit `e4bd9ef`, read 2026-11-10; ported from the AiO New Dawn firmware, GPL v3). It reads and writes UM981/UM982 settings on real receivers. These are facts from its code, to confirm on our module; no code is taken.
- **Reply formats** the fast-path text match has to handle:
  - `CONFIG`: the `$command,…,response: OK` line, then one `$CONFIG,…` line per setting. The `$CONFIG,COM3,…` line is usually the last. The code ends the reply after it, or after 300 ms of silence. Some settings carry a trailing parameter the manual doesn't document: on our UM980 `CONFIG ANTISPOOF ENABLE` reads back as `$CONFIG,ANTISPOOF,CONFIG ANTISPOOF ENABLE 1` (our bench, 2026-11-13, UM980 SPOOFINFO), so match the setting as a prefix, not the whole line.
  - `MODE`: one `#MODE,…;…*` line.
  - `UNILOGLIST`: lines that start with `<`. The first is the count (for example `<   3`), followed by that many log lines. Our UM980 (R4.10Build25621) separates them with a tab and ends each with a space, `<\t2` then `<\tBESTNAVB COM3 0.05 ` (bench, 2026-11-14), so the line reader has to accept tabs.
- **Timeouts:** 5 s per command and 10 s for `SAVECONFIG`. Ours were 1 s for everything.
- **Quiet read:** it sends `UNLOGALL COM1`, `UNLOGALL COM2`, `UNLOGALL COM3` before reading `CONFIG`, because the log stream gets in the way, and it notes that the read stops the GNSS stream for a few seconds. Our fast path reads `CONFIG` with BESTNAVB running, so check on the bench that the binary frames and the `$CONFIG` lines separate cleanly, or quiet the port first.
- **`UNLOGALL` versus `UNLOG`:** it uses `UNLOGALL <port>`; our sequence uses `UNLOG <port>`. The manual documents only `UNLOG`, and `UNLOG <port>` with no message stops every log on that port (§8.4), so ours is the documented form. `UNLOGALL` is presumably an undocumented alias.
- **Logs on before `SAVECONFIG`:** it restores the logs before saving, so the saved settings include them. Our provisioning does the same (logs in step 6, `SAVECONFIG` in step 7).

The original of that code is the AiO v26 ("New Dawn") Teensy firmware (https://github.com/AgOpenGPS-Official/Firmware_Teensy_AiO_26, `lib/aio_system/UM98xManager.cpp`, commit `2551bff`, read 2026-11-10, GPL v3). It adds three details; again facts from its code, and no code is taken:
- **`MODE` is the only query it retries:** up to 3 times, 100 ms apart. The other queries are sent once. That suggests the `MODE` reply can get lost. Our command helper retries every command 3×, which covers it.
- **An example `MODE` reply** from its comments: `#MODE,76,GPS,FINE,2382,246983200,0,0,18,47;MODE ROVER SURVEY,*2A`. The setting sits between the `;` and the `,*`.
- **During a read or write** it stops its own GNSS parser, and it caps a reply line at 512 characters.

### The AiO v26 default set for a UM981
The same firmware's web page loads a default command set for a UM981, a single-antenna receiver with its own INS (`lib/aio_system/web_pages/SimpleUM98xConfigPage.h`). Beside our target table:

| Item | AiO v26 UM981 default | This plan |
|---|---|---|
| Mode | `MODE ROVER SURVEY` | same |
| Baud | `CONFIG COM1 460800`, `COM2 460800`, `COM3 460800` | same |
| PPS | `CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0` (500 ms wide) | same command, 100 ms wide |
| Signals | `CONFIG SIGNALGROUP 1` | `CONFIG SIGNALGROUP 2` |
| Doppler prediction | not set | `CONFIG PSRVELDRPOS DISABLE` |
| Log | `INSPVAXA COM3 0.1` (the receiver's INS solution, 10 Hz) | `BESTNAVB COM1 0.05`, `STADOPB COM1 1` |
| RTK | `CONFIG RTK TIMEOUT 120`, `CONFIG RTK RELIABILITY 3 1`, `CONFIG DGPS TIMEOUT 300` | `CONFIG RTK TIMEOUT 30` only |
| Other | `CONFIG BESTPARA 16.00 10.00`, `CONFIG RTCMB1CB2A ENABLE`, `CONFIG ANTIJAM AUTO`, `CONFIG AGNSS DISABLE`, `CONFIG NMEAVERSION V410`, `CONFIG ANTENNA POWERON`, `CONFIG ANTENNADELTAHEN 0.0000 0.0000 0.0000` | not touched |

Its `CONFIG INS …`, `CONFIG IMUTOANT …`, `CONFIG INSSOL …` and `CONFIG INSDIRECTION AUTO` lines are for the UM981's own INS and don't apply to a UM980 or UM982. The rate and the rover mode agree with ours, which is a second field source for 460800 on all three ports.

## Comparison: the AgOpenGPS UM982 settings
The AiO v4.5 autosteer firmware at https://github.com/renatorgr/Boards (read 2026-11-10, GPL v3) loads the AgOpenGPS file `ConfigUM982D.txt` into a UM982 (`Firmware/v4.5_AiO_WEB/zRxConfig.h`, `RXCFG_UM982D`, 27 commands, then `SAVECONFIG`). It is a field-used command set for the same receiver, so it is a useful check on our dual-mode column. It is not a measurement on our module, and it changes none of our decisions.

| Item | AgOpenGPS file | This plan (UM982 dual) |
|---|---|---|
| Signals | `CONFIG SIGNALGROUP 4 5` | `3 6` on build ≥ 10979 |
| Heading mode | `CONFIG HEADING TRACTOR`, then `CONFIG HEADING VARIABLELENGTH` | `VARIABLELENGTH` only |
| Heading reliability | `CONFIG HEADING RELIABILITY 3` | default (3), not sent |
| Heading offset | `CONFIG HEADING OFFSET 90.0 0.0` | not sent; the firmware applies `baseline_yaw_b` |
| Heading smoothing | `CONFIG SMOOTH HEADING 0` | `CONFIG SMOOTH HEADING 0 0` (UM982, both modes) |
| Mode | `MODE ROVER SURVEY` | same |
| PPS | `CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0` | same, with a 100 ms pulse |
| Ports | COM1, COM2, COM3 at 460800 | same |
| RTK | `CONFIG RTK TIMEOUT 600`, `CONFIG RTK RELIABILITY 3 1`, `CONFIG DGPS TIMEOUT 600` | `CONFIG RTK TIMEOUT 30` only (module default 60) |
| Other | `CONFIG MMP ENABLE`, `CONFIG SBAS DISABLE`, `CONFIG ANTIJAM AUTO`, `CONFIG AGNSS DISABLE`, `CONFIG RTCMB1CB2A ENABLE`, `CONFIG SMOOTH RTKHEIGHT 0` | `CONFIG SBAS DISABLE` and `CONFIG SMOOTH RTKHEIGHT 0` the same; the rest not touched |
| Output | NMEA `GPGGA`, `GPHPR` (and others) at 10 Hz | binary BESTNAVB, STADOPB, UNIHEADINGB at 20 Hz |

Points to take from it:
- **`TRACTOR` and `VARIABLELENGTH` are both sent**, `TRACTOR` first. The manual lists them as modes of one command, so the second probably replaces the first, but that is not confirmed. Check with `CONFIG` after sending both when comparing the two modes on the bench.
- **A second data point for `TRACTOR`:** Balázs Gunics' V4.1 firmware (https://github.com/gunicsba/AgOpenGPS_Boards, `TeensyModules/V4.1/Firmware/Autosteer_gps_teensy_v4_1/zWebPage.h`, `HPR_SETUP`, commit `f57c395`, read 2026-11-10) sets a UM982 up with `CONFIG HEADING TRACTOR` alone, plus `CONFIG HEADING OFFSET 90.0 0.0`, `CONFIG HEADING RELIABILITY 3` and `MODE HEADING2 TRACTOR`. It uses the heading only when the `HPR` quality is 4 (fixed baseline) and drops it after 1 s without `HPR`, the same rule as our `m.yaw.is_valid`.
- **`CONFIG RTK TIMEOUT`** decides how long the receiver keeps an RTK solution after corrections stop. AgOpenGPS raises it to 600 s; the module ships with 60 s. INSLIB bridges outages itself, so the target table sets 30 s.
- **`CONFIG MMP ENABLE`** (multipath mitigation) is worth a bench comparison near the cab roof.
- **A quirk seen in the field:** a UM982 GGA can arrive with `00` satellites and HDOP `9999.0`, and that firmware holds the last good values for up to 2 s. Watch for the same epochs in BESTNAVB and STADOPB; our gating on solution status should already reject them.

## Reference: a working receiver check
The same AiO v4.5 firmware (`Firmware/v4.5_AiO_WEB/zRxCheck.ino`, `zReceiver.ino` and the README's "Receiver check", read 2026-11-10, GPL v3) does the same job for a UM982 and u-blox receivers, and it runs on real boards. It is a reference for behaviour, not code to copy.
- **Same flow:** search the baud rate, identify with `VERSIONA`, compare what the receiver has against a target list, write one command at a time, then `SAVECONFIG`. Its queries go between RTCM messages, never inside one, as our `um980` driver's TX arbiter does.
- **Its timeouts:** it waits 5 s for valid data at 460800, and 15 s for a silent receiver, before it searches the baud rate.
- **A leading CR LF:** the V4.1 firmware it derives from (https://github.com/gunicsba/AgOpenGPS_Boards, `TeensyModules/V4.1/Firmware/Autosteer_gps_teensy_v4_1/zGnss.ino`, commit `f57c395`, read 2026-11-10) sends every command as CR LF, the command, CR LF. The first CR LF ends whatever partial line or frame the receiver already holds. Our arbiter never interleaves, but the same prefix costs two bytes and protects the first command after boot or after dropped bytes; worth adding to the command helper.
- **Differences:** it never sends `FRESET` on its own (its console asks before `FRESET`, `UNLOG` and baud changes), and a receiver found at another baud stays there until the settings are loaded. Our sequence starts with `FRESET` by the user's decision.

## Reference: reading the receiver temperature
The same AiO v4.5 firmware (`Firmware/v4.5_AiO_WEB/zReceiver.ino`, `zReceiver.h`, `zHandlers.ino` and the README, read 2026-11-12, GPL v3) shows a UM982's temperature on its status page. These are facts from its code and README, to confirm on our modules; no code is taken.
- **Command:** a one-shot `HWSTATUSA` every 10 s (`RX_TEMP_MS`). It is sent only when the port is otherwise quiet: data arrived in the last 2 s, no settings read or write is running, no console reply is pending and the TX queue is empty. Polling stops after 3 polls with no answer (`RX_TEMP_TRIES`). The `$command,HWSTATUSA,response: OK` reply is kept off its console.
- **Parsing:** it checks the line's CRC-32 and drops a damaged line. It reads the first field after `;` as thousandths of a °C and rounds it to whole degrees. A value outside −40 000 to 125 000 counts as "not reported". The page shows the reading as current for 30 s.
- **Example** from its README, a UM982 on R4.10Build13495 on the bench (2026-11-10): `#HWSTATUSA,71,GPS,FINE,2444,241114900,0,0,18,13;59493,0.914,1.025,1.805,1,-0.822,0.0,0x84,1,0x0377,0,0*6e81c92f`. It reads that as 59 °C. The three supplies (0.914, 1.025, 1.805 V) are inside the manual's normal ranges. Our module runs R4.10Build18975 and hasn't been checked.
- **Not confirmed:** the README says the temperature mapping is deduced, because the manual marks the field "Reserved". It proposes a cold-start against warm-start comparison and records no result. So this is their deduction, not a measured fact. Our bench check is in Verification 9.
- It sets no warning threshold for the receiver temperature and parses none of the other HWSTATUS fields.
