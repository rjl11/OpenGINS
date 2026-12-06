#!/usr/bin/env python3
"""Summarise the f9p_rate_test.py CSVs: one Markdown table row per run.

Times are from the GNSS reset at the start of each run; spreads are of the
fixed epochs about their median; latency is host time minus GPS time.
"""
import math
import statistics as st
import sys

GPS0, LEAP, WEEK = 315964800, 18, 604800


def med(x):
    return st.median(x) if x else float('nan')


def pct(x, q):
    if not x:
        return float('nan')
    x = sorted(x)
    return x[min(len(x) - 1, int(q * len(x)))]


def ana(path):
    rows = []
    for line in open(path).read().splitlines()[1:]:
        f = line.split(',')
        rows.append(dict(t=float(f[0]), itow=int(f[1]), fix=int(f[2]), carr=int(f[3]), nsv=int(f[4]),
                         hacc=float(f[5]), vacc=float(f[6]), diff=int(f[7]), age=int(f[8]),
                         lat=float(f[9]), lon=float(f[10]), h=float(f[11])))
    # The reset: the first epoch with no fix; times are from it.
    r0 = next((i for i, r in enumerate(rows) if r['fix'] == 0), 0)
    rr = rows[r0:]
    t0 = rr[0]['itow']

    def first(cond):
        r = next((r for r in rr if cond(r)), None)
        return (r['itow'] - t0) / 1000 if r else float('nan')
    dts = [(b['itow'] - a['itow']) for a, b in zip(rr, rr[1:]) if b['itow'] > a['itow']]
    nominal = med(dts)
    dur = (rr[-1]['itow'] - t0) / 1000
    gaps = sum(1 for d in dts if d > 1.5 * nominal)
    tfix = first(lambda r: r['carr'] == 2)
    after = [r for r in rr if (r['itow'] - t0) / 1000 >= tfix] if not math.isnan(tfix) else []
    fixed = [r for r in after if r['carr'] == 2]
    lat = [] if not fixed else [r['lat'] for r in fixed]
    if fixed:
        la0, lo0, h0 = med(lat), med([r['lon'] for r in fixed]), med([r['h'] for r in fixed])
        n = [(r['lat'] - la0) * 111320 * 100 for r in fixed]
        e = [(r['lon'] - lo0) * 111320 * math.cos(math.radians(la0)) * 100 for r in fixed]
        u = [(r['h'] - h0) * 100 for r in fixed]
        sd = (st.pstdev(n), st.pstdev(e), st.pstdev(u))
        mx = (max(map(abs, n)), max(map(abs, e)), max(map(abs, u)))
    else:
        sd = mx = (float('nan'),) * 3
    lat_ms = [(((r['t'] - GPS0 + LEAP) % WEEK) - r['itow'] / 1000) * 1000 for r in rr]
    sv = [r['nsv'] for r in (fixed or rr)]
    tag = path.rsplit('/', 1)[-1][:-4]
    return (f'| {tag} | {1000 / nominal:.1f} | {len(rr)} / {dur:.0f} s | {gaps} | '
            f'{first(lambda r: r["diff"] == 1):.1f} / {first(lambda r: r["carr"] >= 1):.1f} / {tfix:.1f} | '
            f'{100 * len(fixed) / len(after) if after else 0:.1f} % | {med(sv):.0f} ({min(sv)}-{max(sv)}) | '
            f'{med([r["hacc"] for r in fixed]) * 100:.2f} / {med([r["vacc"] for r in fixed]) * 100:.2f} | '
            f'{sd[0]:.1f} / {sd[1]:.1f} / {sd[2]:.1f} | {mx[0]:.1f} / {mx[1]:.1f} / {mx[2]:.1f} | '
            f'{med(lat_ms):.0f} / {pct(lat_ms, 0.95):.0f} | {med([r["age"] for r in rr if r["diff"]])} |')


print('| Run | Rate Hz | Epochs | Gaps | diff / float / fixed s | Fixed after first fix | SV used (fixed) | '
      'hAcc / vAcc cm | sd N / E / U cm | max N / E / U cm | Latency med / p95 ms | Age code |')
print('|' + '---|' * 12)
for p in sys.argv[1:]:
    print(ana(p))
