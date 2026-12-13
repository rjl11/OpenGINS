# Settings

What each setting on the web config page (`/config.html`, the **Config** tab) does. The unit keeps them in flash; a fresh unit starts from the build defaults. Each row's **i** on the page shows the setting's default and allowed range, read from the unit itself, so the page is the place to check them for a given build.

## How a change applies

Next to **Save** the page says, before you save, what each change does:

- **applies live:** used at once, the filter keeps running.
- **restarts the filter:** used at once, but the navigation filter starts again and has to converge again (a few seconds without a filtered position; the outputs fall back to the receiver's position meanwhile).
- **waits for a reboot:** saved now, used after the next reboot (the **Reboot** button at the bottom). The page header says which changes are still waiting.

A save sends only the fields changed on the page, so two open tabs don't overwrite each other's changes. A value outside its range is marked red and blocks the save.

Some sections and rows show only where they apply: the survey pole has no optical flow, wheel pulses or cab roll centre; the dual-antenna rows show only in dual mode; the camera rows only with optical flow on; the Ethernet address rows only with Ethernet on; the Wi-Fi section and Bluetooth only on a Pico 2 W.

The defaults below are those of a default build (`-DPLATFORM=pole`, single antenna). Other build options change some of them; the page shows the defaults of the build that runs.

## GNSS antenna position

Where the GNSS antenna (its phase centre) sits relative to the IMU, in metres, in the body frame: **x** forward, **y** right, **z** down. The filter uses this lever arm to turn the antenna's position into the IMU's and back. Measure it on the vehicle; an error here shows up as a position error that changes with heading and tilt. On the survey pole the antenna is usually straight above the IMU, so only z is non-zero (negative, the antenna is above).

| Setting | Default | Range | Applies |
|---|---|---|---|
| x forward, y right, z down | 0 m | −10 to 10 m | restarts the filter |

## GNSS antenna mode

| Setting | Default | Applies | What it does |
|---|---|---|---|
| mode | single | reboot | **single:** one antenna; the heading comes from the course over ground (needs motion) or the magnetometer. **dual (UM982):** two antennas; the receiver measures the heading between them, also standing still. The receiver is reconfigured at the reboot. Dual with a UM980 or a ZED-F9P fitted falls back to single ("dual refused"). |
| baseline direction | 90° | live | Dual only. Direction of the line from ANT1 to ANT2, in degrees clockwise from forward. 90 = across the vehicle, left to right. Measure it on the vehicle. |
| baseline gate | 0.05 m | live | Dual only. A heading measurement is dropped when its baseline length differs from the running median by more than this, which rejects wrong fixes of the heading. |

## Platform

| Setting | Default | Range | Applies | What it does |
|---|---|---|---|---|
| platform | survey pole | | reboot | **tractor**, **survey pole**, **multirotor UAV** or **fixed-wing UAV**. Decides when the GNSS course counts as a heading (for the magnetometer calibration: tractor driving forward and fixed-wing in straight flight yes, pole and multirotor never), which outputs run (`$PAOGI` on USB on the tractor; Bluetooth to SW Maps on the pole), and which settings below apply. |
| antenna height | 2 m | 0 to 10 m | live | Tractor and survey pole (fixed rod) only. Height of the antenna above the ground along the body's down axis. Above 0 the output position is the point on the ground below the antenna (the pole tip, or the ground under the tractor's antenna), following the tilt while the filter's attitude is good enough, else straight down. 0 = the antenna itself. With this set, set the antenna height to 0 in AgOpenGPS / AgOpenWeb and SW Maps, or it is subtracted twice. |
| pole length from | fixed rod | | live | Survey pole only. **fixed rod**: the antenna height above. **lidar (rodless)**: no rod; a TF-Luna lidar under the antenna, looking down the pole axis, measures the distance to the ground, and the output is the spot its beam hits, at the measured range plus the lidar offset below the antenna. Hold the unit and aim it at the ground. For GIS mapping (5–10 cm), not survey work. While the lidar has no good range, or the attitude isn't good enough for the tilt, no position is sent (GGA with no fix), so SW Maps can't log a wrong point. Planted-pole aiding is off in this mode. Changing it restarts the filter. See [plans/rodless-pole.md](../plans/rodless-pole.md). |
| lidar offset | 0.05 m | 0 to 1 m | live | Shown with the lidar. Distance along the pole axis from the antenna phase centre down to the TF-Luna's front face. Measure it on the mount: it adds straight into the height. |
| cab roll centre | 0 m | 0 to 10 m | live | Tractor only. Height above the ground of the axis the cab rolls about on its suspension. Above 0, the ground point follows the chassis tilt (from the front camera unit's IMU) below that height, not the cab's. 0 = off. |

## Sensors fitted

Turn off what this unit doesn't have: it isn't started or read, and none of its data reaches the filter. A sensor switched on but missing is simply reported as missing on the status page.

| Setting | Default | Applies | What it does |
|---|---|---|---|
| barometer | on | restarts the filter | The BMP581 barometer. Used for the height, see the next row and "Barometer height offset". |
| INS height from | auto | restarts the filter | Where the filter takes its height from. **GNSS (RTK):** the receiver's height, centimetre-level with RTK. **barometer:** a steady relative height (decimetres) whose absolute level follows GNSS through the offset filter below; it carries on smoothly through GNSS outages. **auto:** GNSS on the survey pole, barometer on the other platforms. With the barometer off, GNSS is used anyway. |
| magnetometer | on | restarts the filter | The TM210's magnetometer into the filter (ignored with an ISM330DHCX, which has none), for heading at standstill and before the course over ground is known. Turn it off where the field is badly disturbed. |
| optical flow | on | live | Not on the survey pole. The camera trigger and the optical-flow speed from the Raspberry Pi, fused as a body velocity. |
| wheel pulses | on | live | Not on the survey pole. The two speed pulse inputs (wheel or radar). Measured and shown, not fused yet. |

## Optical-flow camera

Shown with optical flow on. The camera looks straight down.

| Setting | Default | Range | Applies | What it does |
|---|---|---|---|---|
| height | 1 m | 0.1 to 10 m | live | Height of the lens above level ground; scales the flow into a speed. |
| image top | 0° | −180 to 360° | live | Which way the top of the image points, in degrees clockwise from forward. |
| x forward, y right, z down | 0 m | −10 to 10 m | live | Camera position from the IMU in the body frame, for the lever-arm correction of the speed while turning. |

## Front camera unit

Shown with Ethernet on, or with optical flow on (the unit may also talk over USB). These values are sent to the unit once a second, with the camera height and image direction above.

| Setting | Default | Range | Applies | What it does |
|---|---|---|---|---|
| TM171 roll, pitch, yaw | 0° | −180 to 360° | live | How the front unit's TM171 IMU is mounted against the vehicle body. 0 0 0 = level, x forward. |
| TM171 x forward, y right, z down | 0 m | −20 to 20 m | live, but restarts the filter while the TM171 is the IMU in use | TM171 position from the roof IMU (the TM210). |
| TM171 as backup IMU | on | | live | When the roof IMU (TM210 or ISM330DHCX) is lost, the filter switches to the TM171 instead of stopping. |

## Filter tuning

The IMU noise figures for the INSLIB filter. Leave them at the defaults unless you are tuning the filter on logged data (`firmware/tools/inslib_replay.*`).

| Setting | Default | Range | Applies | What it does |
|---|---|---|---|---|
| acc PSD | 2.1e-6 (m/s²)²/Hz | 1e-9 to 0.1 | restarts the filter | Accelerometer white noise. Higher trusts the accelerometers less. |
| gyro PSD | 1e-7 (rad/s)²/Hz | 1e-12 to 1e-3 | restarts the filter | Gyro white noise. |
| gyro bias RW | 7e-7 rad/s/√s | 1e-9 to 0.01 | restarts the filter | How fast the gyro bias may wander. Higher follows bias changes faster but makes the attitude noisier. |
| acc bias RW | 3e-5 m/s²/√s | 1e-7 to 0.1 | restarts the filter | The same for the accelerometer bias. |
| course min speed | 0 (INSLIB: 2 m/s) | 0 to 20 m/s | restarts the filter | Below this speed the GNSS course over ground is not used for the heading. 0 = INSLIB's default. |
| dead reckoning | 60 s | 0 to 3600 s | live | How long the filter keeps giving a position on the IMU alone after the last GNSS fix (coasting). After that it gives only the attitude until the next fix. Speed aiding slows the drift but doesn't extend this. 0 = INSLIB's default, 10 s. |
| GNSS position decimation | 1 | 0 to 100, whole | live | The GNSS position is fused on 1 of every N epochs (10 Hz), the GNSS velocity on all of them. A slowly drifting position error (multipath, single-point fixes) is then followed less. 1 = every epoch; 0 = INSLIB's default (1). 50 helped on a static single-point log; not yet tested with RTK or in motion. |

### Barometer height offset

Shown with the barometer on. The filter learns the offset between the barometer's height and the GNSS height, which gives an absolute height during a GNSS outage. With the barometric INS height it also takes the barometer's weather drift off the absolute height. 0 in any row = INSLIB's default. All restart the filter.

| Setting | Default | Range | What it does |
|---|---|---|---|
| offset fusion interval | 1 s (INSLIB: 10 s) | 0 to 600 s | Shortest time between two barometer / GNSS pairs fused into the offset. Shorter follows the drift faster and makes a smaller height step when GNSS drops out; longer averages more noise. |
| offset sigma inflation | 1.5 (INSLIB: 3) | 0 to 10 | Factor on the barometer and GNSS sigmas before a pair is fused. Lower trusts each pair more and converges faster; higher keeps a single pair from moving the offset far. |
| offset random walk | 0 (INSLIB: 0.3 m/√s) | 0 to 10 m/√s | How fast the offset may drift between pairs (weather, the barometric model's error during climbs). Too low and real drift is rejected as outliers; too high and the offset gets noisy. |
| offset barometer sigma | 0.1 m (INSLIB: 2 m) | 0 to 10 m | Only with the barometric INS height. The barometer's 1-sigma per pair. Too large leaves part of the weather drift in the height as a bias (2 m: 1.4 m on a static overnight log; 0.1 m: 0.17 m rms); too small rejects real height changes in motion. |

## Ethernet (W5500)

Wired output to AgOpenWeb / AgOpenGPS: `$PAOGI` at 10 Hz to the subnet broadcast on UDP 9999, and RTCM from their NTRIP client on UDP 2233 to the receiver. The front camera unit's flow arrives on UDP 5800, and AgOpenGPS module scans on UDP 8888 are answered. All apply live.

| Setting | Default | What it does |
|---|---|---|
| Ethernet fitted | off | A W5500 module on SPI0 (GP16–21). Off = no module; its pins are left alone. On a plain Pico 2 (no Wi-Fi) the W5500 is always on and serves these pages, and this row is hidden. |
| IP address | 192.168.5.124 | Static address. 192.168.5.124 is the address AgOpenGPS expects for its GPS module. |
| subnet mask | 255.255.255.0 | |
| gateway | 192.168.5.1 | 0.0.0.0 = none. |
| DNS server | the gateway | Only with the NTRIP client on and running over the W5500 (a plain Pico 2, or a Pico 2 W with the W5500 fitted): resolves a caster given by name. |

## Corrections (RTCM)

| Setting | Default | Applies | What it does |
|---|---|---|---|
| source | auto | live | Where the receiver's RTK corrections come from: **Ethernet** (AgOpenWeb's NTRIP client), **Bluetooth** (the phone, SW Maps), **USB** (a phone on the USB cable), **NTRIP client** (this unit's own, below) or **auto**, the first source to deliver, until it has been silent for 5 s. Only one source feeds the receiver; the others' frames are dropped. |

## NTRIP client

The unit's own NTRIP client ([plans/ntrip-client.md](../plans/ntrip-client.md)): RTK corrections straight from a caster, or from a base's plain TCP stream, without a phone or AgOpenWeb. Over the Wi-Fi network (not the access point OpenGINS, which has no internet) or the W5500 on a Pico 2 W, over the W5500 on a plain Pico 2. Plain NTRIP only, not NTRIPS (TLS). It tries NTRIP 2.0 first and falls back to 1.0 once when the caster does not understand 2.0; after a failure it waits 1, 2, 4, 8, then 15 s between attempts, and stops for good on a refused login or an unknown mount point until the settings are saved again. Its state is under "NTRIP client" on the status page and on the `NTRIP` USB status line. All apply live; saving restarts the connection.

| Setting | Default | What it does |
|---|---|---|
| NTRIP client | off | On: connect and feed the receiver (as the correction source `ntrip`, or on auto). |
| network | auto | auto: the Wi-Fi network while the unit is joined to one, else the W5500 when fitted (always, on a plain Pico 2). A running connection stays on its network until that network goes down. **Wi-Fi network** or **Ethernet (W5500)** keeps it on one. On a Pico 2 W the W5500 path is written and host-tested, not yet run on hardware. |
| mode | NTRIP caster | NTRIP caster: a request for the mount point, then the stream. Plain TCP: the stream from the first byte (an RTKBase or `str2str` TCP server). |
| caster | empty | Name or IP address, up to 63 characters. |
| port | 2101 | |
| mount point | empty | Needed in NTRIP mode. |
| user name, password | empty | Empty for an open caster; RTK2go wants an e-mail address as the user name. The password is never shown again; leave it empty to keep it. |
| GGA interval | 10 s | The receiver's position to the caster (VRS and nearest-base casters need it); 0 = never. Nothing is sent before the receiver's first fix. |

## NTP server

The unit serves the time on UDP 123 over Wi-Fi and Ethernet, for computers with no internet (the front camera unit, a tablet, a UAV companion computer). The time comes from the receiver's PPS and its fix: stratum 1 while they give it, "unsynchronised" before the first fix (clients then ignore it), and for a while after the PPS is lost (about 11 minutes, with a growing error bound) before it says "unsynchronised" again. On the access point `OpenGINS`, DHCP hands out 192.168.4.1 as the NTP server, so clients that ask for it (most Linux systems) need no setup; elsewhere, point the client at the unit's address. The **NTP** lines on USB and the **NTP server** card on the Details tab show its state.

| Setting | Default | Applies | What it does |
|---|---|---|---|
| NTP server | on | live | Off = every request is dropped (counted on the Details tab). The DHCP on the access point still names the unit as the NTP server. |

## Network console

The USB port's stream on a TCP port, over Wi-Fi (station or the access point `OpenGINS`) and the W5500, for a laptop or phone instead of a cable ([plans/network-serial-port.md](../plans/network-serial-port.md)). It carries whatever the USB port carries, in both directions: the status text (a new client first gets up to 16 KB of the latest whole lines), the field log (`log on`; `field_log.py record socket://<address>:9900`), NMEA mode, the commands, and RTCM in, which counts as the **USB** correction source. Modes are shared: `log on` or `nmea on` from either end applies to both. Raw TCP: `nc <address> 9900`, PuTTY (raw) or pyserial's `socket://`. One client at a time; a new connection replaces the old one. No password, like this page; the commands change nothing stored. The **NET** line on USB and `console` in `/status.json` count clients and bytes.

| Setting | Default | Applies | What it does |
|---|---|---|---|
| Network console | on | live | Off = the port is closed. |
| TCP port | 9900 | live | The port it listens on (1–65535). |

## SW Maps (phone)

Survey pole only. The unit sends NMEA for SW Maps: GGA, RMC and GST at 10 Hz (the pole tip, so set SW Maps' antenna height to 0) and the receiver's GSA and GSV at 1 Hz for the sky plot. RTCM from SW Maps' NTRIP client comes back the same way. On a Pico 2 W, Bluetooth LE runs from boot; in SW Maps choose the "Generic NMEA" instrument over Bluetooth LE and the device `OpenGINS-xxxx`.

| Setting | Default | Applies | What it does |
|---|---|---|---|
| NMEA on USB | off | live | The USB port carries only that NMEA, for a phone on a cable, with no status text. RTCM from the phone on USB is then a correction source. The USB command `nmea off` brings the text back until the next save or reboot. |

## SD card log

A microSD card on the unit records every sensor sample, the filter output and the status text with no computer attached, for tuning the filter and finding faults afterwards. Format the card exFAT (a 32 GB card holds about 65 h with everything on). The log runs from boot for as long as the unit is powered, in files `LOG00001.BIN`, `LOG00002.BIN`, ... When the card is full, the oldest `LOG` file is deleted; rename a file on a PC to keep it. Take the card out to read the logs: `python firmware/tools/field_log.py decode LOG*.BIN` (see [BUILDING.md](../BUILDING.md), "Log tools"). A power cut loses at most the last second. See [plans/sd-card-logging.md](../plans/sd-card-logging.md).

| Setting | Default | Range | Applies | What it does |
|---|---|---|---|---|
| SD log | off | | live | Turns the log on. Off closes the file cleanly. |
| raw IMU bytes | on | | live | The TM210's stream as received, about 56 kB/s: doubles the log. With an ISM330DHCX, its FIFO words as read (`firmware/tools/ism330_to_imu_csv.py` turns them into INSLIB's `imu.csv`). |
| raw receiver bytes | on | | live | Everything the receiver sends on COM1, for re-reading and post-processing (PPK). |
| RTCM in | on | | live | The corrections sent to the receiver: the base's data for post-processing. |
| file size | 256 MiB | 16 to 4095 MiB | next file | Size of each file (about 35 min each with everything on). |
| raw observations | off | 1, 2, 5, 10 Hz | live | The receiver's carrier-phase observations and ephemerides (UM98x `OBSVMCMPB`, F9P `RXM-RAWX` / `RXM-SFRBX`), set in its RAM only. They go into the raw receiver bytes, for post-processing with the RTCM in. 10 Hz adds about 15 kB/s on the receiver link (estimate). |

## Wi-Fi

Pico 2 W only. All apply after a reboot.

| Setting | Default | What it does |
|---|---|---|
| mode | auto | **auto:** join the network; if that fails within 30 s, open the access point `OpenGINS` (192.168.4.1, open) until the next reboot. **network only:** never open the access point. **access point only:** always the access point. |
| network | set at build time (`-DWIFI_STA_SSID`) | Name (SSID) of the network to join. |
| password | as built (`-DWIFI_STA_PASSWORD`) | Leave empty for an open network. The page never shows the saved password; the field stays empty unless you type a new one. |

Over the open access point the unit accepts only **Save**, not the maintenance buttons below.

## Maintenance

Each button asks first.

| Button | What it does |
|---|---|
| Reboot | Restarts the unit; changes waiting for a reboot take effect. The page waits and reloads when the unit is back. |
| Reconfigure GNSS | A UM980 / UM982 is reset (FRESET) and gets the full configuration again; a ZED-F9P is detected again and gets only the settings that differ. Output stops for a few seconds. |
| Reconfigure IMU | Sends the roof IMU's configuration again (the TM210's sequence, or the ISM330DHCX's registers). |
| Revert to defaults | Erases the saved settings; the unit goes back to the build defaults. |
| IMU calibration to factory | Erases all learned IMU calibration (gyro bias, accelerometer, magnetometer, gyro matrix; not the survey pole's learned pole axis, which has its own reset on the Calibration tab); applies at once and restarts the filter. Keep the unit still. The calibration itself is on the **Calibration** tab, explained in [calibration.md](calibration.md). |

### Firmware update

At the bottom of the page, on a build with the network update (`OTA=on`, the default with the web server; [plans/ota-update.md](../plans/ota-update.md)). Refused while the unit runs its open access point `OpenGINS`: use the station network or the W5500. Choose a UF2 built with `OTA=on` and press **Update**: the unit writes it into the flash partition not running and reboots into it, and keeps it once its main loop has run for 4 s. If the new image faults or hangs before then, the previous one boots again. Settings and calibration stay. The output stops for about half a minute. The same from a PC: `python firmware/tools/ota_upload.py <address> app.uf2`. Without the partition table installed (once, over USB, see [BUILDING.md](../BUILDING.md), "Partition table, once per unit") the card says the update is unavailable; `ota` in `/status.json` gives the partition, the last update and any error.
