# Details page

Every value on the web page's **Details** tab (`/status.html`), which shows the unit's whole `/status.json`, one card per section, updated every second. The start page (Status tab) is explained in [status.md](status.md).

## Reading the page

- **Units** come from the key's ending, and the ending leaves the label: `_m` metres, `_mps` m/s, `_mps2` m/s², `_deg` degrees, `_rps` rad/s, `_hz` Hz, `_ms` / `_us` / `_ns` milli-, micro-, nanoseconds, `_s` seconds, `_c` °C, `_pa` pressure (shown in hPa), `_ut` µT, `_dbm` dBm, `_pct` %, `_b` bytes.
- A **dash** is a value not known yet (no fix, no data, not running).
- A **nested object** is a heading row with its values indented under it.
- **Colours:** a `state` of run / up / held is green, an error state red; an `error` other than ok, `dual_refused` and `imu_lost` are red.
- **Counters** count from the last boot. A count of errors, drops or overflows that keeps rising is the first thing to look at. Three axes are written x y z (body frame: forward, right, down) or north east down.
- A card appears only when its part runs: the GNSS heading with a dual antenna, the survey pole card on the pole with an antenna height, Bluetooth on a Pico 2 W.

**Top line:** firmware version (with `-dirty` when built from uncommitted changes) and date, the platform in effect since boot, the uptime and the reason for the last reset.

**Buttons:** **Pause** freezes the page so values can be read and copied, **Resume** goes live again. **Download JSON** saves one file with the status (the one on screen while paused), the settings and the calibration, for bench and field reports. **status.json n of 7 KB** is the document's size: the unit sends at most 7 KB and replaces a longer one with an error, so it turns yellow from 80 % and red from 90 %.

The top level also carries `board` (the main unit's board: `pico2` in the pair, `pico2_w` on a one-board unit) and `unit_wifi` (true when the unit has Wi-Fi and Bluetooth, on its own board or through the coprocessor; the config page shows those settings by it).

## GNSS

The receiver on UART1: a UM980 / UM982 (on its COM1, COM2 or COM3, found at boot) or a ZED-F9P ([gnss.md](gnss.md)).

| Field | Meaning |
|---|---|
| state | `detect` (looking for the receiver at each baud rate), `check`, `provision` (sending the configuration), `prove-rate` (UM98x: checking the logs arrive at 20 Hz), `run`. |
| error | `ok`, or the last error, such as no receiver answering. |
| rate hz | Position logs per second (20 on a UM98x, 10 on a ZED-F9P when running). |
| crc errors | Binary logs with a bad checksum. A few is normal at start; a rising count points to the cable or baud rate. |
| pps edges | PPS pulses seen. Stays 0 without the PPS wire. |
| nmea lines, nmea bad | The receiver's GSA / GSV lines (passed on to SW Maps), and lines with a bad checksum. |
| model, build, antenna | UM980, UM982 or ZED-F9P, its firmware (build, or HPG version on the F9P), and single or dual antenna as running. |
| dual refused | Dual was set but the receiver can't do it (a UM980 or ZED-F9P): it runs single. |
| temp | The receiver's temperature in °C, empty when it isn't reported. UM980 / UM982: from its hardware status log once a second (a field the manual marks reserved, read as the chip temperature; it runs well above room temperature). ZED-F9P: asked every 10 s, HPG 1.50 or later only (±2 °C). |
| supply v | UM980 / UM982: the three core supplies (normal 0.85–1.0, 0.95–1.1 and 1.7–1.9 V). |
| cpu load pct | ZED-F9P (HPG 1.50 or later): the receiver's own CPU load. |
| fix | `rtk-fixed`, `rtk-float`, `ppp`, `dgps`, `sbas`, `single`, `none` or `other` (a position type the firmware does not name). |
| sv used, sv tracked | Satellites in the solution / tracked. |
| hdop | Horizontal dilution of precision: satellite geometry, lower is better. |
| age | Age of the corrections in the solution, in seconds. |
| time from | `pps` when the fix's time comes from the PPS edge (accurate), `arrival` when from the moment the log arrived. |
| lat, lon | The receiver's own position. |
| h ell | Ellipsoid height. |
| h geoid, geoid model | Height above sea level from the geoid table, and which model was used (or the receiver's undulation outside the table). |
| h msl receiver, undulation receiver | The receiver's own sea-level height and geoid undulation. |
| sd | The receiver's 1-sigma, north east up. |

## GNSS heading

Dual antenna only.

| Field | Meaning |
|---|---|
| heading, sd | Heading of the ANT1 → ANT2 line and its 1-sigma. |
| pitch | Pitch of that line. |
| fix | Fix type of the heading solution; `rtk-fixed` is the one to trust. |
| baseline, median | Measured antenna distance now, and its running median. |
| used, gated | Headings given to the filter, and dropped because the baseline was off the median by more than the baseline gate (Config tab). |

## Filter (INSLIB)

The navigation filter on core 1.

| Field | Meaning |
|---|---|
| mode | `FULL` (GNSS and IMU fused), `COASTING` (no GNSS: position from the IMU alone, for the dead-reckoning time), `ATTITUDE_ONLY` (attitude, no position), `NONE`, or `starting`. |
| attitude from | `INS` (the full filter), `AHRS (magnetometer)`, `ARS (gyro, relative yaw)`, `none`. |
| antenna | single or dual as the filter uses it. |
| update mean, update max | Time per filter update. Updates come every 1250 µs (800 Hz), so the max must stay well below that. |
| stack used, stack size | Core 1's stack use. |
| queue drops | Samples lost on the way to core 1, per kind (imu, gnss, baro, speed). Should stay 0. |
| reinits, since reinit | Filter restarts (one at boot, then one per settings change that restarts it), and seconds since the last. |
| imu age, imu lost, imu losses | Time since the last IMU sample; lost when it is too old (the filter then stops); how often that happened. |
| epochs without imu | Filter epochs run without IMU data, so INSLIB sees the loss. |
| rpy, rpy sd | Roll, pitch, yaw and their 1-sigma. |
| standing still | The filter has detected a standstill and uses it as a zero-motion aid. |
| lat, lon, h ell, h geoid, geoid model | The filter's position (of the IMU), with heights as in the GNSS card. |
| vel ned | Velocity north, east, down. |
| height above start | Height above the point where the filter started, positive up. |
| gyr bias, acc bias | The biases the filter estimates now, on top of the calibration. |
| epochs | Measurements fused: `imu`, `gnss`, `yaw` (dual heading), `baro`, `speed_flow`, `speed_wheel`, `speed_used`; and those that came too late for the filter (`gnss_late`, `baro_late`, `speed_late`) or were skipped (`speed_skipped`). |

## Position (outputs)

The position sent by the outputs (`$PAOGI`, NMEA to SW Maps): the filter's when it has one, else the receiver's.

| Field | Meaning |
|---|---|
| source, fix | `ins` (the filter), `gnss` (the receiver's fix) or `none`; the receiver's fix type. |
| hold | Rodless pole with no position: `no range` or `no attitude`. |
| lat, lon, h ell, h geoid, geoid model | The output position and heights. |
| point | `antenna`, or `ground` when an antenna height is set (the pole tip, or the ground under the tractor's antenna). |
| ant height | The antenna height used: the setting, or on a rodless pole the lidar's range plus its offset. |
| range sd | Rodless pole: the range's 1-sigma, added to the down sigma of GST and `$PAOGI`. |
| tilted, tilt | Whether the ground point follows the tilt, and the tilt used. |
| axis sd, axis sd max | 1-sigma of the down axis's direction from the filter's attitude, and the limit (2°) up to which the tilt is followed; above it the point is taken straight down. |
| cab roll, chassis roll, chassis pitch | Tractor with a cab roll centre: the ground point follows the chassis tilt from the front unit's IMU. |
| antenna | The antenna's own position, for comparison. |

## IMU

The roof IMU: a TM210, or an ISM330DHCX found at boot when no TM210 answers ([plans/imu-ism330dhcx.md](../plans/imu-ism330dhcx.md)).

| Field | Meaning |
|---|---|
| type | `TM210` or `ISM330DHCX`. |
| state | TM210: `detect`, `check`, `apply`, `readback`, `verify-output`, `commit`, `commit-readback` (setting up the TM210 at boot), `run`, `listen`, `power-cycle`, `error`. ISM330DHCX: `off`, `run`, `retry`. |
| error | `ok`, or the last error. |
| rate hz | Samples per second (about 800). |
| crc errors, gaps | TM210: frames with a bad checksum. ISM330DHCX: `i2c errors` instead, failed bus transfers. Gaps: missing samples (TM210: by its counter; ISM330DHCX: by the chip's time stamps). |
| temp | The IMU's temperature. The TM210's figure is its own internal reading, not calibrated: after power-on it reads well below the room (about 14 °C below the barometer at a room-temperature start) and climbs for 20–30 minutes, ending a few degrees below. |
| qos | The TM210's own quality figure, 0 to 5 (empty with the ISM330DHCX). |
| odr hz, overruns, read us max, unpaired, time steps, reinits | ISM330DHCX only: the chip's true output rate; FIFO overruns (samples lost on the chip); the longest FIFO read; time slots with only a gyro or only an accelerometer word; jumps of the chip's clock (a restart); configurations after the first. |
| source, source switches | The IMU the filter uses, `roof` (the TM210 or ISM330DHCX) or `front` (the front unit's TM171 as backup), and how often it switched. |
| front | The front unit's TM171 stream: `batches` and `samples` received, `lost` samples, `unit_gaps` (gaps in the unit's own numbering), `synced` (samples timed by the clock sync), `live`, and the chassis roll and pitch from it. |
| acc, gyr | The latest raw sample. |
| noise gyr dps, noise acc | Noise over 0.2 s windows at rest, per axis (gyro in °/s); `noise_still_windows` of `noise_windows` were still. |

## Magnetometer (AHRS)

| Field | Meaning |
|---|---|
| state | `run` (used for the attitude), `off`, `withheld` (survey pole: not trusted; or any platform while re-learning the calibration after a move; see reason). |
| samples hz | Magnetometer samples per second. |
| field | Measured field strength, after the calibration. |
| last fusion | Time since the filter last used it. |
| north | `true` (declination from the field model applied), or magnetic and why. |
| reason | Why it is withheld, such as no GNSS position yet for the field model. |

## Barometer (BMP581)

| Field | Meaning |
|---|---|
| enabled, found | Switched on (Config tab), and found on I2C. |
| rate hz | Samples per second (100). |
| i2c errors, reinits | Failed I2C transfers, and restarts of the sensor after errors. |
| pressure, temp | The last reading. |

## Corrections (RTCM)

| Field | Meaning |
|---|---|
| mode | The source setting: `auto`, `ethernet`, `bluetooth`, `usb` or `ntrip`. |
| active | The source in use now (auto: the first to deliver until it is silent for 5 s). |
| switches | Changes of source. |
| ethernet, bluetooth, usb, ntrip | Per source: complete RTCM `frames` received, `dropped` (not the source in use), and the `age` of the last. |
| to com1 | Frames sent to the receiver. |
| com1 refused | Frames not sent because the receiver wasn't running. |

## NTRIP client

The unit's own NTRIP client, shown with it on ([settings.md](settings.md), "NTRIP client"; [plans/ntrip-client.md](../plans/ntrip-client.md)).

| Field | Meaning |
|---|---|
| state | `off`, `no network`, `connecting`, `reply` (waiting for the caster's answer), `streaming`, `waiting` (before the next attempt, `retry in s`), `gave up` (refused login or unknown mount point: save the settings again to retry). |
| net | The network in use, `wifi` or `ethernet`, or why there is none (for example `no wifi on a pico2`). |
| caster, port, mount | Where it connects; the mount point is empty in plain TCP mode. |
| version, chunked | NTRIP 2 or 1 for this attempt (0 in plain TCP), and whether the caster sends the stream chunked. |
| last error, message, first line | The last failure's class (`none`, `unreachable`, `login`, `mount`, `busy`, `lost`, …), a description, and the caster's first reply line. |
| frames, bytes, data age | RTCM frames and bytes of this stream, and the time since the last data. |
| gga sent | Positions sent to the caster (GGA interval setting). |
| connects, streams | Attempts started, and streams the caster accepted. |
| forwarded, not selected, refused | Frames passed on to the receiver, dropped because another correction source is in use, and refused by the receiver's port. |
| crc errors, skipped | Frames with a bad checksum, and bytes skipped while looking for a frame. |
| held max, tx waits | The most received bytes held back at once, and how often the client waited for room in the receiver's send ring (the caster is then slowed down by TCP, nothing is lost). |

## Ethernet (W5500)

| Field | Meaning |
|---|---|
| state | `off`, `not_found` (the W5500 doesn't answer on SPI), `no_link` (no cable), `up`. |
| ip, mac | Its address. |
| mbps, full duplex | Link speed. |
| link ups | Times the link came up. |
| paogi sent, paogi errors | `$PAOGI` datagrams sent to UDP 9999, and failed sends. |
| rtcm datagrams, rtcm frames | Datagrams received on UDP 2233, and the RTCM frames in them. |
| rtcm crc errors | Frames with a bad checksum. |
| rtcm forwarded, rtcm dropped, rtcm refused | Frames sent on to the receiver, dropped (not the active source), refused (receiver not ready). |
| rtcm age, rtcm from, rtcm last type | Time since the last frame, the sender's address, the last message type (for example 1006, 1077). |
| front datagrams | Datagrams from the front camera unit on UDP 5800. |
| aog scans, aog hellos | AgOpenGPS / AgIO scans and hellos answered on UDP 8888. |

## usb

The USB port's NMEA mode and RTCM input.

| Field | Meaning |
|---|---|
| nmea on | The port carries NMEA for a phone instead of the status text. |
| nmea sent, nmea dropped | NMEA sentences sent, and dropped because the port couldn't keep up. |
| rtcm frames … rtcm last type | RTCM from USB, as in Ethernet. |

## bt

Bluetooth LE to SW Maps (survey pole, Pico 2 W).

| Field | Meaning |
|---|---|
| on, name | Running, and the name it advertises (`OpenGINS-xxxx`). |
| connected, subscribed | A phone is connected; it has asked for the NMEA notifications (SW Maps receives). |
| mtu | The connection's packet size. |
| connections | Connections since boot. |
| nmea sent, nmea dropped, tx bytes | NMEA sentences sent, dropped (send buffer full: the phone doesn't keep up), bytes sent. |
| pass sent, pass dropped | The receiver's own GSA / GSV lines passed on to the phone, and those dropped. |
| late dropped | Sentences queued but dropped unsent because newer ones replaced them. |
| rx bytes, rx overflow, rx long writes | Bytes from the phone (RTCM), bytes lost to a full receive buffer, long writes received. |
| rtcm frames … rtcm last type | RTCM from Bluetooth, as in Ethernet. |

## front

The front camera unit's network link (Ethernet or Wi-Fi).

| Field | Meaning |
|---|---|
| via | `none`, `ethernet` or `wifi`: where the unit talks. |
| beacons | Broadcasts sent while no unit is linked, which the unit finds the Pico by. |
| datagrams, rejected | Datagrams from the unit, and those that were not usable. |
| other | Datagrams from a second unit, ignored. |
| adoptions | Times a unit was taken on (first, restart, new address). |
| unit cfg sent | Settings sent to the unit (once a second). |
| age, from | Time since the unit's last datagram, and its address. |
| sync valid, sync offset, sync drift, sync rtt min, sync rms | Clock sync with the unit: valid, the offset and drift of its clock, the shortest round trip, and the fit's residual. |
| sync requests, sync replies, sync lost, sync send errors | Clock sync messages. |
| wifi datagrams, wifi queue full, wifi send errors | The Wi-Fi side: datagrams received, dropped because the queue was full, failed sends. |

## NTP server

The unit's NTP server ([settings.md](settings.md), "NTP server"; [plans/ntp-server.md](../plans/ntp-server.md)).

| Field | Meaning |
|---|---|
| state | The time from the PPS: `none` (no time yet: no PPS, no fix, or not yet four PPS seconds in a row), `sync` (stratum 1), `holdover` (the PPS or the fix was lost; still stratum 1, with a growing error bound), `lost` (the bound passed 10 ms, about 11 minutes after: "unsynchronised"). |
| pps edges, edge age | PPS pulses since boot, and the time since the last. |
| run intervals, run breaks | Consecutive PPS seconds used for the crystal's rate (up to 16), and how often a gap or a stray pulse broke the run. |
| crystal ppm | How fast the Pico's crystal runs against GNSS time, in parts per million. Should stay steady to a fraction of a ppm. |
| anchors, pps only, steps | Receiver epochs that named a PPS second; seconds counted from the PPS alone since the last such epoch (the receiver keeps pulsing about 30 s after it loses the fix); and times an epoch disagreed with the count (should stay 0). |
| leap, leap rx, leap mismatch | GPS − UTC used (18 s, fixed: UTC has no more leap seconds), the receiver's own figure, and epochs where it differed. A mismatch right after a cold start is the receiver's default before it has read the leap seconds; the time served doesn't change. |
| gps week, disp | The GPS week, and the error bound sent to clients (root dispersion). |
| server on, dropped off | The setting, and requests dropped while it is off. |
| requests, replies, unsynced, bad | Requests received, answered synced (stratum 1), answered "unsynchronised", and dropped as not a client request (other NTP modes, short packets). |
| kisses, capped | Replies are capped at 50 a second: past it, one "slow down" reply a second (`RATE`), and the rest dropped. |
| wifi datagrams, wifi queue full, wifi send errors | On Wi-Fi: requests received, dropped because 8 were already waiting, failed sends. |
| eth datagrams, eth int stamps, eth send errors | On Ethernet: requests received, how many were timed by the W5500's interrupt pin (the rest by polling, up to 1 ms late), failed sends. Shown with Ethernet on. |

## Optical flow

| Field | Meaning |
|---|---|
| enabled, link | Switched on (Config tab), and the Pi is sending. |
| trigger hz, strobe hz, frames hz | Camera trigger pulses, exposure strobes and flow frames per second. |
| crc errors | Flow frames with a bad checksum. |
| features, flags | Features tracked in the last frame, and its flags. |
| cam vel msgs, cv features, cv flags, unit height, unit height ranged, ranged | The front unit's camera velocity messages: count, features, flags, the height it used and whether that came from its rangefinder, and how many used the rangefinder. |
| camera height, camera yaw, camera lever | The camera settings in use (Config tab). |
| anchored | The frame numbering is locked to the trigger pulses. |
| speed, speed sd, speed hz | The last speed, its 1-sigma, and speeds given per second. |
| msgs, used | Flow messages seen, and used in a speed. |
| strobe timed, phase | Frames timed by the strobe (else the trigger), and frames from phase correlation. |
| not anchored, untriggered, free resets, clock synced | Frames before the numbering was locked; frames from a free-running camera, timed by the Pi's clock; restarts of that timing; frames timed by the clock sync. |
| usb frames, usb bad | Flow frames over USB, and bad ones. |
| invalid, no exposure, no gyro | Frames dropped: the Pi marked them invalid or too few features; their exposure time wasn't found; the gyro didn't cover the interval. |
| resyncs, breaks | Re-locks that disagreed with the running count, and frames the Pi reported as dropped. |
| inslib given, inslib used, inslib skipped, inslib late | Speeds given to the filter, used, skipped and too late. |

## Wheel speed

| Field | Meaning |
|---|---|
| enabled | Switched on (Config tab). |
| a hz, b hz | Pulse rates on the two inputs. |
| quadrature, direction | Both inputs carry one quadrature encoder, and its direction. |
| pulses per m, gnss mps, ppm span | Pulses per metre measured against the GNSS distance, the GNSS speed and the time span of that measurement. |
| edges lost | Pulse edges lost because the buffer overflowed. |

## Survey pole

Survey pole with an antenna height set. Its keys are short to keep the document small.

| Field | Meaning |
|---|---|
| state | `moving`, `planted` (the tip rests on the ground), `held` (the tip position is held in the filter). |
| tip err | Mean deviation of the tip's measured acceleration from g over the last window, m/s²; small when the tip stands still. |
| tip speed | The filter's highest tip speed in the last window, m/s (-1: no filter solution). |
| plants | Planted episodes. |
| tip fusions | Tip-stays-put constraints given to the filter. |
| yaw fits, yaw rejects | Heading corrections from the pole's sway, accepted and rejected. |
| fit | The last heading fit: `result` (used, rejected, skipped for too few fixes or too little sway), `n` fixes, `spread` of the antenna positions (m), `dpsi` the heading correction (°), `sd` its 1-sigma (°), `rms` the fit residual (m). |
| mag | The magnetometer trust check: `trusted`, the worst field-strength error against the model (`norm_err_pct`), the worst dip-angle error (`dip_err`, °), the tilt range covered (`tilt_range`, °), and the heading difference from the filter (`res`, `res_sd`, °). |

## Lidar (TF-Luna)

The survey pole's rodless mode ([plans/rodless-pole.md](../plans/rodless-pole.md)). Only `rodless` (no) shows when the pole runs with a fixed rod.

| Field | Meaning |
|---|---|
| rodless, found, valid | Rodless mode on; the TF-Luna answered on I2C at boot; the range is usable now (a good reading at most 200 ms old, and at least half the readings of the last 100 ms good). |
| rate hz | Readings per second (100). |
| range, sd | The median of the good readings in the last 100 ms, and its 1-sigma (at least the rated 6 cm). |
| n good, n | Good readings and all readings in that window. |
| age | Age of the newest good reading. |
| last, amp | The last reading's state (`ok`, `low_amp`, `overload`, `too_close`, `too_far`) and its return strength (below 100 is weak). |
| low amp, overload, out of range | Readings rejected for each reason since boot. Many weak ones: dark or wet ground, or a grazing angle. |
| i2c errors, config errors, reinits | Failed I2C transfers; settings (mode, enable, rate) the sensor didn't take at start, which stop the driver; and restarts of the sensor after it stopped answering. |

## IMU calibration

A summary; the full view is the Calibration tab ([calibration.md](calibration.md)).

| Field | Meaning |
|---|---|
| record | The calibration's flash record number. |
| imu id | `ok` (the IMU matches the stored calibration), `waiting for the IMU`, or `unknown (not learning)` when the IMU gave no ID. A different IMU (another TM210, or an ISM330DHCX in its place) drops the stored calibration, and learning starts anew. |
| still | The unit is still now. |
| gyro bias, accelerometer, magnetometer, gyro matrix | Each group: `in use` or `none`, and `auto` or `hold`. |

## Wi-Fi

| Field | Meaning |
|---|---|
| state | `off`, `joining`, `up`, `retry` (failed, trying again later), `ap` (running the open access point). |
| ssid, ip | The network (or the access point's name) and the address. |
| rssi | Signal strength; below about -80 dBm the pages get slow. |
| ap clients | Devices on the access point. |
| joins, drops | Times the link came up, and went down or failed to join. |
| http busy | Page requests refused because all transfer slots were busy. |

## CPU load

| Field | Meaning |
|---|---|
| core0, core1 | Per core: `load` (share of time doing work), `loop_max` (longest loop pass), `idle_pass` and `idle_min` (time of an idle pass, typical and shortest), `idle_passes_per_s`, `work_passes_per_s`. Core 1 runs only the filter, so its longest pass is the one to watch. |
| die temp | The chip's own temperature (uncalibrated, a few degrees off). |

## mem

Memory use on the Pico (core 0; core 1's stack is under the filter).

| Field | Meaning |
|---|---|
| heap size b | Bytes between the end of the static data and the heap limit. |
| heap peak b, heap used b, heap free b | The most the heap ever grew to, what is allocated now, and what was never taken (size minus peak). |
| stack0 size b | The room core 0's stack has, down to the end of the heap. |
| stack0 reserved b | What the linker reserves of it (2 KB); deeper is unguarded. |
| stack0 used b | The deepest core 0's stack has gone. |

## USB log

| Field | Meaning |
|---|---|
| on | The field log runs (`log on` on the USB port). |
| bytes per s | Log data rate. |
| dropped bytes | Bytes lost because USB couldn't keep up. |

## SD card log

The microSD log ([settings.md](settings.md), "SD card log"; [plans/sd-card-logging.md](../plans/sd-card-logging.md)). Written, not yet run on a card.

| Field | Meaning |
|---|---|
| state | `off`, `waiting`, `finding card`, `mounting`, `reading card`, `making a file`, `logging`, `stopping`, or the error that stopped it (`no card`, no FAT32 / exFAT file system, no contiguous space, …). |
| card, card mib, fs, free mib | A card found, its size, its file system and the free space. |
| file, file mib, file used kib | The `LOGnnnnn.BIN` being written, its reserved size, and how much of it is used. |
| files made, files deleted | Files created, and the oldest `LOG*.BIN` deleted to make room (files renamed to anything else are kept). |
| bytes per s, minutes left | Log data rate, and the time the free space lasts at that rate. |
| ring used, ring max | The buffer in front of the card: now and its peak. |
| busy max us, busy hist | The longest card write stall, and how many fell below 1, 4, 16, 64, 256 ms and above. |
| fs step max us | The longest file-system call (the log pauses during one). |
| dropped bytes, dropped recs, errors, last error | Data lost because the buffer was full, card errors, and the last one. |

## UART ring overflows

| Field | Meaning |
|---|---|
| imu, gnss | Bytes lost because the IMU or GNSS receive ring overflowed. Should stay 0. |
