#!/usr/bin/env python3
"""Convert an ISM330DHCX SD log to INSLIB's replay imu.csv (Allan runs).

  field_log.py decode LOG*.BIN -o DIR      (writes DIR/raw_imu.bin, config.txt)
  ism330_to_imu_csv.py DIR [--out OUT] [--average N]

With the ISM330DHCX as the roof IMU (plans/imu-ism330dhcx.md) the SD log's
RAW_IMU records hold the chip's FIFO words as read, 7 bytes each (tag, three
int16), so raw_imu.bin is a plain sequence of them. This script decodes them
as firmware/core/drivers/ism330/ism330_fifo.c does and writes the same rows
as tm210_to_imu_csv.py (whose Writer it uses):
    t_us, gyr_frd_xyz [rad/s], acc_frd_xyz [m/s^2], imu_temp_c [degC]
which external/INSLIB/tools/allan_variance.py reads directly.

- Time slots: gyro, accelerometer and timestamp words with the same TAG_CNT
  make one sample. A slot missing a word is skipped and counted.
- Time is the chip's own timestamp, unwrapped, in steps of
  1 / (40000 * (1 + 0.0015 * FREQ_FINE)) s; FREQ_FINE comes from config.txt
  (imu_freq_fine=, written by the firmware), else --freq-fine, else 0.
- Frame and units as the firmware: FRD = (x, -y, -z), ±8 g at 0.244 mg/LSB
  as specific force, ±1000 dps at 35 mdps/LSB. The axis mapping is still to
  be confirmed on the bench (phase 2).
- Temperature: the last temperature word (1.6 Hz), NaN before the first.
- Gaps (SD records lost, FIFO overruns) up to --max-fill-ms are linearly
  interpolated, since allan_variance.py assumes one sample period; a longer
  gap or a backward step (reboot) starts a new segment. One segment gives
  <out>/imu.csv, several <out>/segNN/imu.csv.
- --average N writes the mean of each N samples.
"""

import argparse
import json
import math
import os
import re
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tm210_to_imu_csv import Writer  # noqa: E402

WORD = 7
TAG_GYRO, TAG_ACC, TAG_TEMP, TAG_TS = 1, 2, 3, 4
G0 = 9.80665
GYR_SCALE = 35.0e-3 * math.pi / 180.0
ACC_SCALE = 0.244e-3 * G0
ODR_HZ = 833.0
CHUNK = WORD * (1 << 16)


def freq_fine_from_config(log_dir):
    path = os.path.join(log_dir, "config.txt")
    if not os.path.exists(path):
        return None, None
    imu, ff = None, None
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = re.match(r"(imu|imu_freq_fine)=(.*)", line.strip())
            if m and m.group(1) == "imu":
                imu = m.group(2)
            elif m:
                try:
                    ff = int(m.group(2))
                except ValueError:
                    pass
    return imu, ff


def slots(path, stats):
    """(ticks_raw u32, gyro counts, accel counts, temperature) per time slot."""
    temp = float("nan")
    cur = None  # [cnt, g, a, ts]

    def close():
        if cur is None:
            return None
        _, g, a, ts = cur
        if g is not None and a is not None and ts is not None:
            return ts, g, a, temp
        if g is not None or a is not None:
            stats["unpaired"] += 1
        return None

    with open(path, "rb") as f:
        while True:
            data = f.read(CHUNK)
            if not data:
                break
            if len(data) % WORD:
                stats["trailing_bytes"] = len(data) % WORD
                data = data[:len(data) - len(data) % WORD]
            for i in range(0, len(data), WORD):
                w = data[i:i + WORD]
                tag, cnt = w[0] >> 3, (w[0] >> 1) & 3
                stats["words"] += 1
                if tag == TAG_TEMP:
                    temp = 25.0 + struct.unpack_from("<h", w, 1)[0] / 256.0
                    continue
                if tag not in (TAG_GYRO, TAG_ACC, TAG_TS):
                    stats["other_tags"] += 1
                    continue
                if cur is not None and cnt != cur[0]:
                    s = close()
                    if s:
                        yield s
                    cur = None
                if cur is None:
                    cur = [cnt, None, None, None]
                if tag == TAG_GYRO and cur[1] is None:
                    cur[1] = struct.unpack_from("<3h", w, 1)
                elif tag == TAG_ACC and cur[2] is None:
                    cur[2] = struct.unpack_from("<3h", w, 1)
                elif tag == TAG_TS and cur[3] is None:
                    cur[3] = struct.unpack_from("<I", w, 1)[0]
    s = close()
    if s:
        yield s


def convert(args):
    imu, ff = freq_fine_from_config(args.log_dir)
    if imu is not None and imu != "ISM330DHCX":
        sys.exit(f"config.txt says imu={imu}: use tm210_to_imu_csv.py for a TM210")
    if args.freq_fine is not None:
        ff = args.freq_fine
    ff = ff or 0
    tick_us = 1e6 / (40000.0 * (1.0 + 0.0015 * ff))
    step_ticks = 1e6 / (ODR_HZ * (1.0 + 0.0015 * ff)) / tick_us
    max_fill_ticks = args.max_fill_ms * 1000.0 / tick_us

    out = args.out or args.log_dir
    os.makedirs(out, exist_ok=True)
    w = Writer(out, args.average, args.min_minutes * 60)
    stats = {"words": 0, "unpaired": 0, "other_tags": 0, "gaps_filled": 0, "duplicates": 0, "breaks": []}
    last_raw, ticks, prev = None, 0, None
    for ts, g, a, temp in slots(os.path.join(args.log_dir, "raw_imu.bin"), stats):
        v = (g[0] * GYR_SCALE, -g[1] * GYR_SCALE, -g[2] * GYR_SCALE,
             a[0] * ACC_SCALE, -a[1] * ACC_SCALE, -a[2] * ACC_SCALE)
        if last_raw is None:
            ticks = ts
            w.begin(round(ticks * tick_us))
        else:
            d = (ts - last_raw) & 0xFFFFFFFF
            if d == 0:
                stats["duplicates"] += 1
                continue
            if d >= 0x80000000 or d > max_fill_ticks + step_ticks:
                why = "backward step or restart" if d >= 0x80000000 else f"gap of {d * tick_us / 1000:.1f} ms"
                stats["breaks"].append({"after_t_us": round(ticks * tick_us), "why": why})
                ticks = ts if d >= 0x80000000 else ticks + d
                w.begin(round(ticks * tick_us))
                prev = None
            else:
                n_miss = round(d / step_ticks) - 1
                if n_miss > 0 and prev is not None:
                    stats["gaps_filled"] += 1
                    pt, pv = prev
                    for k in range(1, n_miss + 1):
                        fr = k / (n_miss + 1)
                        w.sample(round((pt + d * fr) * tick_us),
                                 [pv[i] + (v[i] - pv[i]) * fr for i in range(6)], temp, filled=True)
                ticks += d
        w.sample(round(ticks * tick_us), v, temp)
        prev = (ticks, v)
        last_raw = ts

    if w.f is None and not w.segments:
        sys.exit("no gyro/accelerometer samples in raw_imu.bin")
    segs = w.finalize()
    summary = {"log_dir": os.path.abspath(args.log_dir), "freq_fine": ff, "tick_us": tick_us,
               "average": args.average, "max_fill_ms": args.max_fill_ms, **stats, "segments": w.segments}
    with open(os.path.join(out, "convert.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(f"FREQ_FINE {ff} (tick {tick_us:.4f} us), words {stats['words']}, unpaired slots "
          f"{stats['unpaired']}, gaps filled {stats['gaps_filled']}, segment breaks {len(stats['breaks'])}")
    for s in w.segments:
        state = "dropped (too short)" if s.get("dropped") else s["path"]
        print(f"  {s['duration_s'] / 3600:6.2f} h, {s['samples_in']} samples "
              f"({s['filled']} filled), {s['rows']} rows -> {state}")
    if not segs:
        sys.exit("no segment long enough")
    best = max(segs, key=lambda s: s["duration_s"])
    print(f"next: python external/INSLIB/tools/allan_variance.py {best['path']} "
          f"--plot {os.path.join(os.path.dirname(best['path']), 'allan.pdf')}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__[__doc__.index("  field_log"):])
    ap.add_argument("log_dir", help="directory written by field_log.py decode (raw_imu.bin, config.txt)")
    ap.add_argument("--out", help="output directory (default: the log directory)")
    ap.add_argument("--freq-fine", type=int, help="INTERNAL_FREQ_FINE, if config.txt lacks it")
    ap.add_argument("--average", type=int, default=1, help="write the mean of each N samples (default 1)")
    ap.add_argument("--max-fill-ms", type=float, default=200, help="longest gap to interpolate (default 200 ms)")
    ap.add_argument("--min-minutes", type=float, default=10, help="drop segments shorter than this (default 10)")
    args = ap.parse_args()
    if args.average < 1:
        ap.error("--average must be >= 1")
    convert(args)


if __name__ == "__main__":
    main()
