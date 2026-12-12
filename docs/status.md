# Status pages

What the web page's **Status** tab (the start page, `/`) and **Details** tab (`/status.html`) show. Both read `/status.json` from the unit once a second. The settings are explained in [settings.md](settings.md), the calibration in [calibration.md](calibration.md).

## Status (start page)

Made to be read at a glance on a phone. Each card and tile has a coloured edge: **green** is fine, **yellow** works with a limitation, **red** is a fault, **grey** is off or not fitted.

### Header and footer

- **LIVE** (green) while the page gets an update every second; **STALE n s** (red) when updates stopped, with the page greyed out; **OFFLINE** before the first one. A stale page shows old values, so check the Wi-Fi before trusting it.
- **up …**: time since the unit started.
- Footer: CPU load of both cores and the chip temperature, the firmware version and date, and why the unit last reset (power on, watchdog, software reboot…). A watchdog reset points to a firmware fault.

### Warnings

Yellow or grey lines above the cards, whichever card you look at:

| Warning | Meaning |
|---|---|
| Filter restarted after a settings change: aligning again | For 15 s after a filter restart. The attitude and position need some time to settle again. |
| Backup IMU in use (front unit TM171): roof IMU lost | The roof IMU (TM210 or ISM330DHCX) stopped sending, and the filter runs on the front camera unit's IMU. Expect a worse attitude; check the roof IMU's cable. |
| Dual antenna set, but the receiver can't: running single antenna | Dual mode is set, but the receiver is a UM980 or a ZED-F9P (or refused the dual setup). |
| Reboot to apply: … | Settings saved on the Config tab that take effect only after a reboot. |
| Settings are the build defaults (nothing saved) | Nothing has been saved on this unit yet. |

### The three main cards

Their order depends on the platform: on the survey pole the position comes first, on the UAVs the filter.

**GNSS fix:** the receiver's own fix.

- The big text: **RTK FIXED** (green, centimetres), **RTK FLOAT**, **PPP**, **DGPS**, **SBAS**, **SINGLE** (yellow), **NO FIX** (red). While the receiver is still being found or set up, its state instead (detect, provision…), and the error in red if it fails.
- **SVs** satellites used / tracked, **HDOP**, **±** the receiver's horizontal 1-sigma, **corr** the age of the corrections in use (RTK, DGPS, PPP only). Corrections older than a few seconds degrade RTK.

**Filter (INSLIB):** the navigation filter on core 1.

- The big text is the filter mode:
  - **FULL** (green): GNSS and IMU fused; position, velocity and attitude all valid.
  - **COASTING** (yellow): no GNSS for a while; the position runs on the IMU alone (dead reckoning) and gets worse with time, until the dead-reckoning limit on the Config tab.
  - **ATTITUDE** (yellow): only roll, pitch and yaw, no position (before the first GNSS fix, or after coasting ran out).
  - **NONE** / **starting** (red): no output yet.
- **att** where the attitude comes from: **INS** (the full filter), **AHRS (magnetometer)** (yaw from the magnetometer), **ARS (gyro, relative yaw)** (yaw only relative to the start).
- **roll**, **pitch**, **yaw** in degrees; **speed** in km/h; **course** (direction of travel, shown from 0.5 m/s up); **standing still** when the filter has detected a standstill and uses it as a zero-motion aid.
- A red **IMU lost: filter stopped** banner when the IMU sends nothing: the filter stops rather than keep an old solution.

**Position:** the position the outputs send (`$PAOGI`, NMEA to SW Maps, …). **Tap it to copy** latitude and longitude.

- **source**: **ins** (green, from the filter) or **gnss** (yellow, the receiver's own fix, used while the filter has no position), with the receiver's fix type. **none** (red) when nothing is sent; on a rodless pole **rodless** then says why: **no range** (the lidar has no good reading) or **no attitude** (the tilt isn't known well enough).
- **height**: the height above sea level from the geoid model (RH 2000 in Sweden, see the main README), else **h ell**, the ellipsoid height.
- **point**: **antenna**, or **ground** when an antenna height is set: the pole tip or the ground under the tractor's antenna. **tilt** is the tilt used for that point, or **vertical** when the attitude isn't good enough and the point is taken straight down.

### Sensor tiles

The tiles below the cards; the platform's most important ones come first.

| Tile | Shows |
|---|---|
| IMU | **OK** with its rate (about 800 Hz) and temperature, or its start-up state and error. |
| GNSS receiver | **OK** with the model (UM980 / UM982 at 20 Hz, ZED-F9P at 10 Hz), the rate and the receiver's temperature, or its start-up state and error. |
| GNSS heading | Dual antenna only: the heading between the antennas, its fix and its 1-sigma. |
| Barometer | **OK** with rate, temperature and pressure, **missing** (switched on but not found on I2C), **no data** (found but sending nothing) or **off**. |
| Magnetometer | **OK** with the field strength and whether the yaw points at true or magnetic north; **withheld** or **untrusted** with the reason (for example no GNSS position yet for the field model, on the pole a field that doesn't match the model, or re-learning the calibration after a move); **off**. |
| Wheel speed | Pulse rate on input A, or **no pulses**, or **off**. |
| Optical flow | Frames per second from the camera, **no link** (the Pi sends nothing), **no frames** (linked but no camera frames) or **off**. |
| Wi-Fi | **up** with the signal strength, **AP** with the number of connected clients, or the joining state. |
| Ethernet | Only when fitted: **up** with its IP, **no link** (no cable) or **missing** (the W5500 doesn't answer). |
| Bluetooth | Survey pole: **advertising** (no phone), **connected** (phone connected but not reading NMEA yet), **NMEA on** (SW Maps receives). |
| Front camera | While the front camera unit talks to the unit: its address, whether its clock is synced, and a link to its preview page. |
| Pole | Survey pole: **moving**, **planted** (the tip stands on a point) or **held** (the tip is held in the filter), with the counts of plants and yaw fits. |
| Lidar | Rodless survey pole only: **OK** with the range and rate, **no range** (readings too weak, too near or too far, or none; with the last reading's state) or **missing** (the TF-Luna doesn't answer on I2C). |
| Calibration | How many of the four IMU calibrations are in use, and whether the unit is still. |
| Corrections | Where RTCM comes from (Ethernet, Bluetooth, USB) and how long ago the last frame came; **receiver** when the receiver gets corrections on another port (a PC on its USB-C); **none**. |

## Details

Every value in `/status.json`, one card per section, updated every second. Each field is explained in [details.md](details.md); below is the overview. Units come from the key's suffix (`_m` metres, `_deg` degrees, `_ms` milliseconds, …); a dash is a value that isn't known yet. States and errors are coloured.

- **Pause** freezes the page, so values can be read and copied. **Resume** goes live again.
- **Download JSON** saves one file with the status (the one on screen while paused), the settings and the calibration, for bench and field reports.
- **status.json n of 7 KB**: how big the status document is. The unit can send at most 7 KB; a longer one is replaced by an error, so this turns yellow from 80 % and red from 90 %.

The top line shows the firmware version, the platform in effect, the uptime and the last reset reason.

### The cards

| Card | What it holds |
|---|---|
| GNSS | Receiver state and error, the log rate, CRC errors, PPS edges, the receiver's NMEA lines (GSA / GSV for SW Maps). Model, firmware build and antenna mode. The receiver's temperature (UM98x also its supply voltages, ZED-F9P its CPU load). The last fix: type, satellites, HDOP, correction age, time source (`pps` when the time comes from the PPS edge, else `arrival`), position, ellipsoid and sea-level heights, the receiver's undulation, and 1-sigma per axis. |
| GNSS heading | Dual antenna only: heading, its sigma, pitch, fix, the baseline length and its median, and how many headings were used or gated out (baseline gate on the Config tab). |
| Filter (INSLIB) | Mode, attitude source, antenna mode, the time per filter update (mean / max µs, of the 1250 µs between IMU samples), stack use, samples dropped from the queues to core 1, filter restarts, IMU age and losses. Attitude with sigmas, standing still, position, velocity (north, east, down), height above the start, the estimated gyro and accelerometer biases, and the count of each measurement fused (`epochs`). |
| Position (outputs) | What the outputs send: source, position, heights, antenna or ground point. For the ground point also the antenna height, whether it is tilted, the cab-roll values (tractor), the tilt, the attitude sigma against its limit, and the antenna's own position. |
| IMU | Which roof IMU was found (TM210 or ISM330DHCX), state and error, rate, CRC errors (TM210) or I2C errors (ISM330DHCX), gaps, temperature, the TM210's own quality figure or the ISM330DHCX's FIFO figures, which IMU is in use (`roof` or the front unit's) and how often it switched, the front unit's IMU stream, the latest raw accelerometer and gyro values, and the noise measured at rest. |
| Magnetometer (AHRS) | `run`, `off` or `withheld` (survey pole: not trusted, or re-learning after a move), sample rate, field strength, time since the last fusion, which north, and the reason when withheld. |
| Barometer (BMP581) | Switched on, found, rate, I2C errors, restarts, pressure and temperature. |
| Corrections (RTCM) | The source setting, the one in use and how often it switched; per source the frames, the frames dropped (not the source in use) and the age of the last; frames sent to the receiver's COM1, and refused (receiver not ready). |
| NTRIP client | Shown with the client on: state, the network in use, caster and mount point, the last error with the caster's reply, frames and bytes received, the age of the last data, and the frames passed to the receiver or dropped. |
| Ethernet (W5500) | State, MAC, link speed, `$PAOGI` sent and failed, RTCM datagrams and frames received with errors and the last message type, the front unit's datagrams, AgOpenGPS scans answered. |
| NTP server | The time from the PPS (state, PPS edges, the Pico crystal's rate against GNSS, the error bound, the leap seconds) and the server's requests, replies and drops on Wi-Fi and Ethernet. |
| Optical flow | Camera trigger, strobe and frame rates, the camera settings, the speed measured, and the counts of frames used or rejected at each step. |
| Wheel speed | Pulse rates on both inputs, quadrature, the measured pulses per metre, lost edges. |
| Survey pole | Detector state (moving, planted, held), the tip's error and speed, plants, tip fusions, yaw fits, and the magnetometer trust check. |
| IMU calibration | The calibration record, whether the IMU's ID matches, still or moving, and each group's state; the full view is the Calibration tab. |
| Wi-Fi | State, network, IP, signal, joins and drops, and page requests refused because all transfer slots were busy. |
| CPU load | For each core: load, the longest loop pass, and the idle and work pass rates; the chip temperature. Core 1 runs only the filter, so a long pass there is worth reporting. |
| USB log | Whether the field log runs (`log on` on USB), its rate and dropped bytes. |
| SD card log | Whether the SD log runs (or why not: no card, no file system, card full), the card and its free space, the file being written and how full it is, the rate, the longest card write stall and file-system step, the buffer peak, dropped bytes and errors. |
| UART ring overflows | Bytes lost because the IMU or GNSS receive ring overflowed. Should stay 0. |
| mem | Heap and core 0 stack use: how much of the heap was ever taken and how deep core 0's stack went. Shown last. |
| usb, bt, front | The NMEA and RTCM counters of the USB port and Bluetooth (survey pole), and the front camera unit's link: beacons, datagrams, clock sync. |

Counters count from the last boot. A counter of errors, drops or overflows that keeps rising is the thing to look at first.
