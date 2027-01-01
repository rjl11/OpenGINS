# Platform decision: RP2350 pair first, ESP32-P4 second

## Context
Two versions of the unit exist: the RP2350 pair in this repo (a Pico 2 main unit and a Pico 2 W coprocessor, [coprocessor-split.md](coprocessor-split.md)) and a port to the ESP32-P4, with an ESP32-C5 for Wi-Fi and Bluetooth, in the sister repo ESP32_GNSS_SMART. This plan records which one development focuses on, and what would change that. The ESP32 plans and results stay in the sister repo.

## Decision (2026-12-24)
**Development focuses on the RP2350 pair until it is finished and field-tested. The ESP32-P4 is the planned second platform.** `firmware/core/` stays platform-free so that a later move is cheap.

The reason is how far each version has come, not timing or RAM.

## State when decided

| | RP2350 pair | ESP32-P4 (+ C5) |
|---|---|---|
| Firmware | nearly all features written, many bench-tested on one board; the pair's own code (Phases 0–5) not yet run on the bench | filter bench and radio-link bench; no sensor drivers, web page or outputs |
| Mean filter time per IMU sample, standing still | 256–284 µs measured at 150 MHz; about 150 µs at 266 MHz (estimate, not yet measured) | about 125 µs (from the bench's per-call means) |
| Worst filter update | 1.64 ms measured at 150 MHz; about 0.9 ms at 266 MHz (estimate, not yet measured) | 0.83 ms with core 0 idle; 1.03 ms with Ethernet, SD writes and the Bluetooth host running, no C5 connected (synthetic drive) |
| Free RAM | 142 KB heap on the main unit (static figure) | 165 KB internal at worst in the radio-link bench, plus 32 MB PSRAM; only 17 KB left for code in internal RAM, before the sensor drivers |
| Execution | bare metal, nothing preempts the filter core | FreeRTOS; an internal flash erase while the filter runs is not tested |

The filter times come from different test data and slightly different calls, so they show the order of size, not a ranking. RP2350 figures: [rp2350-feasibility.md](rp2350-feasibility.md) and [ram-usage.md](../docs/ram-usage.md).

- **Timing doesn't decide it.** The RP2350 is simpler and more predictable, but the P4 kept every update inside the 1.25 ms sample period. TM210 samples carry their own clock and GNSS epochs are tied to PPS, so a little interrupt jitter does little harm.
- **External RAM doesn't decide it.** It helps logs, web pages and maps; the filter stays in internal RAM on either chip. The split already eased the Pico's shortage.
- **The P4 has more room to grow:** built-in Ethernet, 4-bit SD, a camera interface, no overclock.
- **The ESP32-C5 is for networking only.** The filter alone took 83 % of its one core.

## Order of work
1. Finish the P4's radio-link bench with the ESP32-C5 (gate W0 in the sister repo: throughput, a 1 h run, 50 C5 resets, the filter under load). It was already under way; the P4's next phases wait for the pair (user, 2026-12-24).
2. Soak-test the pair's link, then run the pair on the tractor and the pole. What that teaches about the filter, receiver and calibration holds on either chip.
3. Meanwhile, move reusable logic from `main.c` into `firmware/core/`, and split `uart_dma.h` into a platform-free header and the Pico driver. The port needs both.
4. On the P4, test the filter in real time during internal flash erases, the main unknown left about its timing.

## When to switch focus to the P4
Any one of these is a reason to decide again:
- camera flow and navigation should run on one chip;
- the unit needs much more memory or network throughput than the pair has;
- the link between the two Picos proves unreliable.
