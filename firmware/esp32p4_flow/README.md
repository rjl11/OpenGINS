# ESP32-P4 optical flow

Can an ESP32-P4 run downward-camera optical flow at 100 Hz? This folder answers that on a [Waveshare ESP32-P4-ETH](https://docs.waveshare.com/ESP32-P4-ETH) (ESP32-P4NRW32X: two RISC-V cores at 360 MHz on chip rev v1.x and 400 MHz on v3.x, 32 MB flash, 32 MB in-package PSRAM, 2-lane MIPI CSI, IP101 Ethernet PHY).

It started as a separate repository (ESP32-P4-FLOW, up to its commit a34b887) and moved here on 2026-12-11; work continues here. Agent and build notes: [CLAUDE.md](CLAUDE.md). How it fits the rest of the unit: [plans/front-camera-unit.md](../../plans/front-camera-unit.md), "Alternative: an ESP32-P4 instead of the SBC".

The first step is a CPU benchmark on synthetic frames, with no camera yet. The board renders a smooth noise texture at a known sub-pixel shift between two frames, then times two flow algorithms on them and compares their result with the true shift:

- **SAD** is block matching in the style of PX4FLOW: 8×8 blocks on a grid, a full ±4 px search, an equiangular sub-pixel fit and the median over the blocks (`components/flow/flow_sad.c`). It comes in two versions:
  - **SAD-C** is plain C.
  - **SAD-PIE** runs the 8×8 SAD on the P4's 128-bit PIE SIMD unit (`components/flow/sad_pie.S`). Each byte difference is `max − min`, and the 16 lanes are summed by multiply-accumulating with ones into the XACC accumulator. The search area is first copied into one aligned 8-byte-wide strip per horizontal offset, because PIE loads ignore the low address bits. A self-test at boot checks it against the C kernel, offset by offset.
- **LK** is pyramidal Lucas-Kanade with the settings the Pi flow program passes to OpenCV: up to 60 Shi-Tomasi features chosen best-per-cell on an 8×8 grid, a 15 px window, 2 pyramid levels (1 at 64×64), and a stop after 10 iterations or a step under 0.03 px. It also uses OpenCV's exit when the steps oscillate. The result is the median of the tracks (`components/flow/flow_lk.c`). As in OpenCV, every pyramid level has a replicated border, so a window never has to clamp at the edge. Its time covers the current frame's pyramid plus the tracking. Feature detection is timed on its own (`detect_ms`), because a stream only detects again when too few features are left. It comes in four versions:
  - **LK** uses float sampling and sums.
  - **LK-FIX** uses fixed point as OpenCV does: Q14 bilinear weights and intensities scaled ×32 in int16.
  - **LK-PIE** is the same fixed point on the PIE unit (`components/flow/lk_pie.S`), with three kernels:
    - a 16-lane bilinear patch sampler (unaligned rows through `ld.128.usar` + `src.q`, bytes widened with `vzip.8`, `vmul.s16` with shift 9);
    - a vector subtract;
    - a dot product into the 40-bit XACC.

    The gradients come from patches sampled one pixel left, right, up and down, so all the per-pixel work runs on PIE. A 15 px window takes 15 of the 16 lanes. A boot self-test checks the kernels against C, and `components/flow/pie_probe.c` prints what the PIE instructions do on the chip.
  - **LK-PIE30** is LK-PIE with 30 features.

  With LK-PIE the Shi-Tomasi detection also runs on PIE (`components/flow/det_pie.S`), one image row at a time:
  1. central-difference gradients (unaligned loads widened to int16);
  2. the products dx², dx·dy and dy² shifted right by 5, so a 3×3 sum can't overflow int16;
  3. horizontal 3-sums into a ring of 3 rows, then a 3-row add for each evaluated row.

  The minimum eigenvalue stays scalar, on every second pixel as before. It is skipped where its upper bound (a + c) / 2 can't beat the cell's best. With two cores, each core takes half of the evaluated rows. A self-test compares the 3×3 sums with C using the same quantization.

Each case runs at 64×64, 160×120 and 320×200. The frames sit in internal SRAM, or in PSRAM in the `pie_split` run, and are flushed from the cache before every frame, as if a camera DMA had just written them. Each case runs on one core, then split across both. In the split runs a worker task pinned to core 0 (`components/flow/par.c`) takes every second row of blocks, or every second feature, of the same frame. Every run is 500 frames after a 20-frame warm-up. At 100 Hz the budget is 10 ms per frame.

## Build and run

You need ESP-IDF 6.2 with the esp32p4 target. On this PC it is installed through EIM; activate it in PowerShell first:

```powershell
. C:\Espressif\tools\Microsoft.master.PowerShell_profile.ps1
```

Find the chip revision. The board has a CH343 USB-serial chip on its USB-C port:

```powershell
esptool --port COMx chip-id
```

Build for that revision: `rev1` for v1.x and `rev3` for v3.x. A build for one revision does not run on the other. Delete `sdkconfig` when you switch revisions.

```powershell
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.rev1" build
```

```powershell
idf.py -p COMx flash monitor
```

To save the table to a file instead of watching the monitor (this needs pyserial, which the IDF Python environment has):

```powershell
python tools\capture.py COMx results.txt
```

## Results

Measured on 2026-11-21 on chip rev v1.3 at 360 MHz, `-O2`, with the code running from flash through the cache. Times are the mean per frame in ms, with the frames in internal SRAM. The budget at 100 Hz is 10 ms. The full tables, with p99, max and iteration counts, are in `results/`:

- `det_pie` is the latest run: every algorithm, SRAM only, with the PIE detection.
- `lk_pie` is the same run before the PIE detection.
- `pie_split` adds the PSRAM rows for SAD and the first LK.
- `plainC` is the first run, with LK stopping at 0.01 px and pyramids without borders.

| Resolution | SAD-C, 1 core | SAD-C, 2 cores | **SAD-PIE, 1 core** | **SAD-PIE, 2 cores** | SAD error |
|---|---|---|---|---|---|
| 64×64 | 6.09 | 3.08 | **1.03** | **0.54** | 0.068 px |
| 160×120 | 10.7 | 6.14 | **1.81** | **1.08** | 0.064 px |
| 320×200 | 17.7 | 9.01 | **3.07** | **1.68** | 0.062 px |

| Resolution | LK (float), 1 / 2 cores | LK-FIX, 1 / 2 cores | **LK-PIE, 1 / 2 cores** | **LK-PIE30, 1 / 2 cores** | Detect C, 1 core | **Detect PIE, 1 / 2 cores** | LK error |
|---|---|---|---|---|---|---|---|
| 64×64 | 11.1 / 5.74 | 11.2 / 5.76 | **4.04 / 2.15** | **2.08 / 1.14** | 0.40 | **0.26 / 0.18** | 0.011 px |
| 160×120 | 19.3 / 10.1 | 19.2 / 10.0 | **7.03 / 3.88** | **3.76 / 2.19** | 2.36 | **1.21 / 0.67** | 0.011 px (0.010 with 30) |
| 320×200 | 20.4 / 11.1 | 20.3 / 11.1 | **8.07 / 4.87** | **4.74 / 3.16** | 8.77 | **3.97 / 2.11** | 0.010 px |

LK, LK-FIX and the C detect column use the C detection on one core. LK-PIE and LK-PIE30 use the PIE detection, split across the cores in the 2-core runs. Accuracy is the same with either detection.

What this shows:

- **Both algorithms now fit 100 Hz at 160×120 with room to spare.** SAD-PIE takes 1.8 ms on one core. LK-PIE with pi/flow's settings takes 7.0 ms on one core (p99 7.7 ms) and 3.9 ms split across two (p99 4.2 ms). With 30 features it takes 3.8 ms on one core and 2.2 ms on two.
- **LK-PIE is 2.5–2.8 times faster than float LK in the same build, with the same accuracy** (0.010–0.011 px), and 3.6 times faster than the first LK (25.1 ms). The rest of the gain came from three changes:
  - pi/flow's stop rule (0.03 px instead of 0.01 px) and OpenCV's oscillation exit, which leave about 3 iterations per feature and level;
  - replicated pyramid borders, which together with the stop rule save about 25 %;
  - halving the features, which halves the time.
- **Fixed point alone gains nothing** (LK-FIX ≈ LK). The core needs about 2 cycles per instruction (loads stall in-order), and a sampled pixel costs about 15 instructions with either int or float. Only SIMD reduces the instruction count: one 16-pixel row takes about 40 PIE instructions instead of about 240 scalar ones.
- **What is left in LK-PIE:**
  - The pyramid build and the copy into bordered buffers, scalar and not split, which is why 320×200 costs about 1 ms more than 160×120.
  - The per-feature float setup.
  - Feature detection, which only runs when too few features are left. On PIE it is 2.0–2.2 times faster than C on one core (1.2 ms at 160×120, 4.0 ms at 320×200) and about 4 times faster split across both cores (0.67 and 2.1 ms). See "Feature detection on PIE" below.
- **SAD-PIE** is 5.8–5.9 times faster than SAD-C, about 2 cycles per pixel compared instead of 12. Most of what remains is the scalar strip copy and texture check.
- **The split across both cores** brings the times to 51–63 % of one core. It helps least where the unsplit pyramid build is a larger share (LK-PIE at 320×200), and at 160×120 SAD, where 7 rows of blocks split 4 to 3.
- **PSRAM against SRAM** (from `pie_split`): 1–4 % slower for C code, and 4–27 % slower for SAD-PIE, which is fast enough to wait on memory. Frames for the PIE kernels should go to internal SRAM; a 160×120 frame is 19 KB.
- **Accuracy:** LK is about 6 times more accurate than SAD on this texture (0.01 against 0.06 px). PIE and the split don't change either result.

### Feature detection on PIE

The row kernels do about 130 PIE instructions per 16 pixels, against about 90 scalar instructions per evaluated pixel before. They also compute every pixel, where the C version only evaluated every second pixel in each direction. How the remaining time on one core splits between that row work and the scalar eigenvalue step is not measured. Detection runs only when tracking has lost too many features, so in a stream the 0.67 ms at 160×120 on two cores is an occasional cost, not a per-frame one.

## Camera: OV9281 on the MIPI CSI port

`cam/` is a second ESP-IDF project that streams the INNO-MAKER CAM-MIPI9281RAW-V2 (OV9281, mono, global shutter) and runs the flow on live frames. It shares the flow code with the benchmark through `components/flow`. How it is set up:

- **Driver:** Espressif's `esp_video` 2.6 with `esp_cam_sensor` 2.7, which has an OV9281 driver: 2-lane MIPI, RAW8, 640×400 at 100 fps (`cam/sdkconfig.defaults`). The SCCB address is 0x60, as in the Linux driver, which needs `CONFIG_CAMERA_OV9281_SID_LOW`. The camera I2C uses GPIO 8 (SCL) and 7 (SDA), as in Waveshare's examples.
- **Capture:** the app asks for `V4L2_PIX_FMT_SBGGR8`, so the ISP is bypassed and the sensor's mono bytes come through as they are.
- **Cable:** the camera has the 15-pin Raspberry Pi connector and the board the 22-pin one, so it needs a 15-to-22-pin cable.
- **Flow:** each frame's 160×120 centre crop is copied into SRAM. SAD-PIE and LK-PIE (with detection on every frame) run on it, split across both cores.
- **Exposure:** the first 100 frames use the sensor's test pattern, which checks the data path without light. After that a simple auto-exposure sets the exposure (5–1071 lines of 9.1 µs), then the gain (0–94), targeting a crop mean of 100.
- **Output:** once a second it prints the frame rate, the frame interval, dropped frames, exposure and gain, the crop's brightness, both flow results and their times. After 4 s it prints a 160×100 thumbnail of the whole frame; `tools/thumb_from_log.py` turns it into a PNG.

Build and run, after activating ESP-IDF as above:

```powershell
cd cam
```

```powershell
idf.py -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;../sdkconfig.defaults.rev1" build
```

```powershell
idf.py -p COMx flash monitor
```

### First light (2026-11-21, `results/2026-11-21_cam_first_light.txt`)

- **The sensor is detected and streams at 100.1 fps** (frame interval 9.99 ms) with no dropped frames. The test pattern comes through intact (crop mean 125, min 0, max 255), so the CSI path and the RAW8 bypass work.
- **The scene was very dark** (an evening room). Auto-exposure ran to the maximum exposure (9.7 ms) and maximum gain and still reached only a crop mean of 21 above the black level of 16. The stretched thumbnail (`results/2026-11-21_cam_first_thumb_dark_stretched.png`) shows the room, so the image is real.
- **The flow can't work in that light.** On the low-contrast crop, SAD finds a few blocks and reads near 0 px for a still camera. LK finds no feature above its threshold.
- **Times on live frames** at this texture: SAD 0.2 ms, LK tracking 0.6 ms, detection 1.0 ms on two cores. On a well-lit, textured scene they will be closer to the benchmark figures.
- **Printing the thumbnail** at 115200 baud stalls the loop for about 3 s once; that second shows 26 fps.

### Lit, textured scene (2026-11-21, `results/2026-11-21_cam_textured.txt`)

The camera was pointed at a lit desk with a keyboard, cables and papers (`results/2026-11-21_cam_textured_thumb.png`), standing still.

- **Rate:** 100.1 fps, frame interval 9.99 ms, no dropped frames.
- **Exposure:** auto-exposure settles at the full 9.7 ms exposure and gain 8, with a crop mean of about 90. A few highlights clip at 255.
- **Detection** finds 45–49 Shi-Tomasi features in the 160×120 crop, and LK keeps all of them.
- **The two methods agree.** The 1-second means of SAD and LK are within about 0.1 px of each other, for example +0.32 / +0.01 against +0.33 / −0.01 px, and −0.14 / −0.02 against −0.12 / −0.01 px. They sit around 0 px for the still camera.
- **Time per frame on two cores:** SAD-PIE 0.87 ms, LK-PIE tracking 2.4 ms, detection (on every frame here) 1.07 ms. That is about 4.4 ms of the 10 ms frame. LK tracking takes 2.4 ms here, against 3.9 ms in the benchmark, because it tracks 46 features instead of 60.

An earlier lit run, with the camera facing a plain wall (`results/2026-11-21_cam_lit_blank_wall.txt`), shows the other side. SAD found a few blocks and read about 0 px. LK found no feature above its threshold and reported nothing instead of a wrong value.

### Hand-held motion (2026-11-21, `results/2026-11-21_cam_motion_hand.txt`, plot `results/2026-11-21_cam_motion_hand.png`)

Setup:
- Exposure capped at 2 ms (220 lines), with auto-exposure making up the rest in gain.
- Console at 921600 baud, so the thumbnail no longer stalls the frame loop.
- Each method's frame-to-frame flow summed into a path, logged at 10 Hz as `P` lines and plotted by `tools/plot_motion.py`.

The camera was held still, slid sideways and back, then up and down, then moved faster, then held still. There is no ground truth: the motion was by hand.

- **The pipeline holds up under motion.** 100.1 fps and no dropped frames for 74 s. After the 100 test-pattern frames, neither method missed a single frame. LK tracking took 1.5–4.2 ms per frame on two cores (more with more features), SAD about 1.0 ms, detection 1.1 ms. That keeps the total under 6.5 ms of the 10 ms frame.
- **Slow motion: the methods agree.** In the 100 ms intervals where LK moved less than 2 px per frame, the median ratio of SAD speed to LK speed is 0.92. The 1-second means match closely, for example +1.32 against +1.47 px and −1.24 against −1.40 px per frame.
- **Faster motion: SAD under-reads.** Where LK moved 2 px per frame or more, the median ratio drops to 0.39. Its ±4 px search can't see motion beyond 4 px per frame, so the blocks whose minimum lands on the edge are dropped, and the median of the rest reads low. LK, with two pyramid levels, follows larger motion: the 1-second means reach 4–9 px per frame where SAD reads 1–2.
- **After the fast part neither path came back to its start.** LK swung by ±500 px and finished 170 px from SAD in x. Some of that is hand motion with no fixed end point. Some is likely motion blur (2 ms at speed), brightness steps from the auto-exposure changing gain every 5 frames (both methods assume constant brightness), and LK losing features in fast moves (down to 2–10).
- **Standing still at the end** (47–74 s, 2706 frames), both paths drift the same way in x: SAD −0.027 px per frame and LK −0.018 px per frame. Whether that is a bias or the camera settling can't be told from this run.

What a proper motion test needs next:
- a known motion: a slide along a ruler back to a mark, or a turntable;
- the exposure and gain held fixed during the run;
- a larger or coarse-to-fine SAD search for faster motion;
- the gyro de-rotation that the Pi front camera unit does (`pi/flow`, `--tm171`).

## Ethernet: flow frames to the Pico over UDP

The camera app sends its flow on the board's Ethernet port, as `flow_link` frames. This is the format the Pico takes from the Pi front camera unit, defined in the repo's `common/flow_link.h`, which `components/flow` includes directly. So the P4 can stand in for the Pi in that link.

- **Hardware:** the P4's internal EMAC with the IP101 PHY: SMI on GPIO 31 (MDC) and 52 (MDIO), PHY reset on GPIO 51, PHY address 1. The RMII pins and clock are the EMAC defaults, as in Waveshare's `11_ethernetbasic`. The IP101 driver is `espressif/ip101` from the component registry (ESP-IDF 6.x). The code is in `cam/main/net.c`.
- **Address:** DHCP by default. A static address is set under `P4 flow camera` in menuconfig (`CONFIG_CAM_ETH_STATIC`).
- **Frames:** one `FLOW_MSG_FLOW` datagram per frame pair, to UDP port 5800 (the Pico's `APP_ETH_FRONT_PORT`). Contents:
  - LK's median displacement in normalised image units: pixels divided by `CONFIG_CAM_FOCAL_PX`, default 467, the lens's nominal 2.8 mm over 3 µm pixels at 640 wide, as pi/flow assumes without a calibration;
  - its 1-sigma, 1.2533 × MAD / √n as in pi/flow;
  - the features used, the exposure, and `FLOW_F_VALID` / `FLOW_F_DROPPED`;
  - `pi_time_us`, this unit's `esp_timer` clock at the newer frame's dequeue.
- **Clock sync:** each `FLOW_MSG_TIME_REQ` is answered at once with a `FLOW_MSG_TIME_RESP` carrying the same clock, as the Pi does.
- **Destination:** frames go to `CONFIG_CAM_FLOW_DEST_IP` (broadcast by default) until the first clock sync request. After that they go to the address the requests come from, so the Pico's address doesn't need setting. This also gets them through a PC firewall, which lets replies in but drops unsolicited broadcasts.

`tools/flow_udp_listen.py --cam <board IP>` plays the Pico on a PC. It sends one clock sync request a second, then receives and checks the frames: CRC, sequence gaps, and the displacement back in pixels.

### First run (2026-11-21, `results/2026-11-21_eth_udp_pc.txt`)

The board got its address by DHCP on the bench network, and the PC listened on the same subnet. The camera was standing still.

- **Frames:** 100.1 frames per second received, with 0 CRC errors and 0 sequence gaps over 15 s. Every frame was valid, with about 30 features and a mean displacement within ±0.006 px.
- **Clock sync:** every request answered. Round trip 296–744 µs, median 315 µs, through the PC's network stack. The board's turnaround from receiving the request to sending the reply is 1–8 µs.
- **Board side:** the status line counts frames sent, send errors and clock sync requests answered: 100 a second, 0, and 1 a second.

## Next steps

- **Faster SAD-PIE:** build the strips with `esp.src.q` or unaligned PIE loads instead of the scalar copy, vectorise the texture check, and put the hot code in IRAM.
- **Faster LK-PIE:**
  - vectorise the pyramid build and split it across the cores;
  - vectorise the detection's eigenvalue step;
  - in a stream, keep the strongest features tracked from frame to frame instead of detecting again.
- **Camera:**
  - test in good light or with IR lighting;
  - shorter exposure for motion (about 1–2 ms) with the gain to make up for it;
  - external triggering through the OV9281's trigger input;
  - a PPA or ISP crop and downscale to the flow resolution instead of the plain centre crop;
  - tracking features from frame to frame instead of detecting them on every frame.
- **Ethernet output:**
  - test with the real Pico + W5500;
  - add `FLOW_MSG_CAM_VEL` once a gyro and a rangefinder are on the unit.
- **Height and attitude:** add rangefinder and gyro de-rotation, as on the Pi front camera unit.
