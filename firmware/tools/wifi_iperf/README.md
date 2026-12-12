# Wi-Fi iperf test build

A Pico 2 W program that only joins a Wi-Fi network and runs lwIP's iperf2-compatible TCP server (`lwiperf`, port 5001), to measure the CYW43439 link without the rest of the firmware. Based on pico-examples' `pico_w/wifi/iperf`. The firmware in `firmware/` has no iperf in it; flash the normal `app.uf2` back after the test.

## Build

```bash
cmake -S firmware/tools/wifi_iperf -B firmware/tools/wifi_iperf/build -G Ninja
ninja -C firmware/tools/wifi_iperf/build
```

Output `firmware/tools/wifi_iperf/build/wifi_iperf.uf2`. Options:

| Option | Default | |
|---|---|---|
| `WIFI_SSID` / `WIFI_PASSWORD` | `MyWiFi` / empty | empty password joins an open network |
| `IPERF_WND_MSS` | 8 | `TCP_WND` and `TCP_SND_BUF` in MSS; the firmware's `lwipopts.h` uses 4 |
| `IPERF_CLK_266` | ON | the firmware's 266 MHz clock and CYW43 SPI divider 3; OFF gives the SDK's 150 MHz and divider 2 |
| `IPERF_CLIENT_IP` | empty | empty: the Pico is the server (host → Pico); an address: the Pico sends a 10 s test to that host's `iperf -s` every 15 s (Pico → host) |

Power save is off (`CYW43_NONE_PM`), so the figure is the link's, not the PM mode's. Use a separate build folder per option set.

## Run

Flash it like the firmware (`BUILDING.md`, "Flash"); back up what is on the Pico first and load the backup afterwards: `picotool save -f backup.uf2`, `picotool load -f -x backup.uf2` (the settings records at the end of the flash are outside both images and stay). Right after `save -f` the Pico is still rebooting and a `load` fails with `rebooting`: retry after a few seconds. The USB serial port prints the address, each test's result and the RSSI every 10 s. From a host on the same network, preferably wired so only the Pico's Wi-Fi hop is measured, with iperf **2** (`sudo apt install iperf`; lwiperf does not speak iperf3):

```bash
iperf -c <pico address> -i 1 -t 10        # server build: host -> Pico
iperf -s -i 1                             # client build: Pico -> host
```

iperf 2.1 and later can't run `-r` / `-d` against lwiperf's server (`expected reverse connect did not occur`; `-C` refuses `-r`), hence the client build for the other direction. Its host must accept port 5001 from the Pico (not from inside WSL 2's NAT).

## Results

2026-12-12, from flow (Raspberry Pi 5) over its wired `eth0` to the router, the Pico 2 W on MyWiFi at RSSI −61 to −62 dBm, 266 MHz, 10 s tests:

| TCP window | host → Pico | Pico → host |
|---|---|---|
| 8 × MSS (11.7 KB) | 21.8 Mbit/s | 22.2–22.4 Mbit/s |
| 4 × MSS (5.8 KB, the firmware's) | 14.8 Mbit/s | 16.2 Mbit/s |

Ping 1.6 ms. The firmware's own web server gave about 11 Mbit/s with four parallel `config.html` downloads the same day.
