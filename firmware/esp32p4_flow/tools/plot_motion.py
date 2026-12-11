"""Plot the camera app's 10 Hz path lines (P <ms> <sad x> <sad y> <lk x> <lk y> <n> <sad miss> <lk miss>).

    python tools/plot_motion.py log.txt motion.png

Top: the summed frame-to-frame flow in x and y for SAD-PIE and LK-PIE (pixels of the 160x120 crop).
Bottom: LK features in use and the frames each method had no result for.
"""
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    src, dst = sys.argv[1], sys.argv[2]
    t, sx, sy, lx, ly, n, ms, ml = ([] for _ in range(8))
    with open(src, encoding="utf-8", errors="replace") as f:
        for line in f:
            p = line.split()
            if len(p) != 9 or p[0] != "P":
                continue
            try:
                vals = [float(v) for v in p[1:]]
            except ValueError:
                continue
            for lst, v in zip((t, sx, sy, lx, ly, n, ms, ml), vals):
                lst.append(v)
    if not t:
        sys.exit("no P lines")
    t = [v / 1000.0 for v in t]

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    a1.plot(t, sx, color="#1f77b4", label="SAD x")
    a1.plot(t, lx, color="#1f77b4", linestyle="--", label="LK x")
    a1.plot(t, sy, color="#d62728", label="SAD y")
    a1.plot(t, ly, color="#d62728", linestyle="--", label="LK y")
    a1.set_ylabel("summed flow [px]")
    a1.grid(alpha=0.3)
    a1.legend(ncol=4, loc="upper left")
    a2.plot(t, n, color="#2ca02c", label="LK features")
    a2.plot(t, ms, color="#1f77b4", label="SAD frames missing (total)")
    a2.plot(t, ml, color="#d62728", label="LK frames missing (total)")
    a2.set_xlabel("time since streaming started [s]")
    a2.grid(alpha=0.3)
    a2.legend(ncol=3, loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(dst, dpi=110)
    print(f"{len(t)} points, {t[0]:.1f}..{t[-1]:.1f} s; end: SAD {sx[-1]:+.1f} {sy[-1]:+.1f} px, "
          f"LK {lx[-1]:+.1f} {ly[-1]:+.1f} px; missing SAD {ms[-1]:.0f}, LK {ml[-1]:.0f}")


if __name__ == "__main__":
    main()
