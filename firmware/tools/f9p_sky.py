#!/usr/bin/env python3
"""F9P sky check: satellites and signals per constellation and band.

Sets RAM only: 1 Hz, every system on (GPS, GLONASS, Galileo, BeiDou, QZSS,
SBAS), UBX-NAV-SIG and UBX-NAV-SAT on USB. Optionally forwards RTCM from a
raw TCP stream, so "used" includes the RTK solution. After a warm-up it
averages over the remaining epochs and prints, per constellation, the
satellites tracked / used, and per signal the count tracked, carrier
locked and used, with the median C/N0. Raw rows go to --csv.
A hardware reset afterwards (`ubx_cfg.py PORT reset`) brings back the
configuration in flash. Uses ubx_cfg.py from the same folder.

    python3 f9p_sky.py /dev/ttyACM0 --rtcm <host>:<port> -t 240 --warmup 60 --csv sky.csv
"""
import argparse
import socket
import statistics as st
import struct
import sys
import time

import ubx_cfg as u

ENA = [('GPS', 0x1031001f), ('SBAS', 0x10310020), ('GAL', 0x10310021), ('BDS', 0x10310022),
       ('QZSS', 0x10310024), ('GLO', 0x10310025)]
KEYS = [(0x30210001, 1000), (0x30210002, 1),          # 1 Hz
        (0x20910348, 1), (0x20910018, 1)]             # NAV-SIG, NAV-SAT on USB
GNSS = {0: 'GPS', 1: 'SBAS', 2: 'Galileo', 3: 'BeiDou', 5: 'QZSS', 6: 'GLONASS'}
SIG = {(0, 0): 'L1C/A', (0, 3): 'L2C-L', (0, 4): 'L2C-M',
       (1, 0): 'L1C/A',
       (2, 0): 'E1C', (2, 1): 'E1B', (2, 5): 'E5bI', (2, 6): 'E5bQ',
       (3, 0): 'B1I D1', (3, 1): 'B1I D2', (3, 2): 'B2I D1', (3, 3): 'B2I D2',
       (5, 0): 'L1C/A', (5, 1): 'L1S', (5, 4): 'L2C-M', (5, 5): 'L2C-L',
       (6, 0): 'L1OF', (6, 2): 'L2OF'}
ORDER = [0, 6, 2, 3, 5, 1]


def valset_ram(port, items):
    payload = struct.pack('<BBH', 0, 1, 0)
    for k, v in items:
        payload += struct.pack('<I', k) + v.to_bytes(u.KEY_SIZE[(k >> 28) & 7], 'little')
    r = port.request(0x06, 0x8a, payload, None, timeout=3.0)
    if r != 'ack':
        sys.exit(f'CFG-VALSET {r}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('port')
    ap.add_argument('--rtcm', help='host:port of a raw RTCM3 TCP stream')
    ap.add_argument('-t', '--time', type=float, default=240)
    ap.add_argument('--warmup', type=float, default=60, help='seconds left out of the summary')
    ap.add_argument('--csv')
    a = ap.parse_args()
    port = u.Port(a.port, 38400)
    valset_ram(port, [(k, 1) for _, k in ENA] + KEYS)
    sock = None
    if a.rtcm:
        h, p = a.rtcm.rsplit(':', 1)
        sock = socket.create_connection((h, int(p)), timeout=10)
        sock.setblocking(False)
    csv = open(a.csv, 'w') if a.csv else None
    if csv:
        csv.write('t,itow,gnss,sv,sig,cno,quality,used_pr,used_cr,elev\n')
    elev = {}
    epochs = []      # per NAV-SIG after warm-up: list of (gnss, sv, sig, cno, quality, pr_used, cr_used)
    carr = []
    t0 = time.monotonic()
    port.buf = b''
    while time.monotonic() - t0 < a.time:
        if sock:
            try:
                d = sock.recv(4096)
                if d:
                    port.write(d)
            except BlockingIOError:
                pass
        port.read_some(0.05)
        for c, i, pl in port.frames(0):
            if (c, i) == (0x01, 0x35) and len(pl) >= 8:
                for k in range(pl[5]):
                    g, sv, cno, el = struct.unpack_from('<BBBb', pl, 8 + 12 * k)
                    elev[(g, sv)] = el
            elif (c, i) == (0x01, 0x07) and len(pl) >= 92:
                if time.monotonic() - t0 >= a.warmup:
                    carr.append((pl[21] >> 6) & 3)
            elif (c, i) == (0x01, 0x43) and len(pl) >= 8:
                itow = struct.unpack_from('<I', pl, 0)[0]
                rows = []
                for k in range(pl[5]):
                    g, sv, sig, _f, _pr, cno, q, _cs, _im, fl = struct.unpack_from('<BBBBhBBBBH', pl, 8 + 16 * k)
                    rows.append((g, sv, sig, cno, q, (fl >> 3) & 1, (fl >> 4) & 1))
                    if csv:
                        csv.write(f'{time.time():.1f},{itow},{GNSS.get(g, g)},{sv},{SIG.get((g, sig), sig)},'
                                  f'{cno},{q},{(fl >> 3) & 1},{(fl >> 4) & 1},{elev.get((g, sv), "")}\n')
                if time.monotonic() - t0 >= a.warmup:
                    epochs.append(rows)
    if not epochs:
        sys.exit('no NAV-SIG after the warm-up')
    n = len(epochs)
    fixed = sum(1 for x in carr if x == 2)
    print(f'{n} epochs after a {a.warmup:.0f} s warm-up; RTK fixed {fixed} / float '
          f'{sum(1 for x in carr if x == 1)} of {len(carr)}. Counts are means per epoch.')
    print('| System | Signal | Satellites tracked | Signals tracked | Carrier locked | Used | C/N0 median dB-Hz |')
    print('|---|---|---|---|---|---|---|')
    for g in ORDER:
        sv_tr = [len({r[1] for r in e if r[0] == g and r[3] > 0}) for e in epochs]
        sv_used = [len({r[1] for r in e if r[0] == g and r[5]}) for e in epochs]
        sigs = sorted({r[2] for e in epochs for r in e if r[0] == g})
        if not sigs:
            print(f'| {GNSS[g]} | – | 0 | | | | |')
            continue
        print(f'| **{GNSS[g]}** | all | {st.mean(sv_tr):.1f} (used {st.mean(sv_used):.1f}) | | | | |')
        for s in sigs:
            tr = [sum(1 for r in e if r[0] == g and r[2] == s and r[3] > 0) for e in epochs]
            lk = [sum(1 for r in e if r[0] == g and r[2] == s and r[4] >= 5) for e in epochs]
            us = [sum(1 for r in e if r[0] == g and r[2] == s and r[5]) for e in epochs]
            cn = [r[3] for e in epochs for r in e if r[0] == g and r[2] == s and r[3] > 0]
            print(f'| | {SIG.get((g, s), s)} | | {st.mean(tr):.1f} | {st.mean(lk):.1f} | {st.mean(us):.1f} | '
                  f'{st.median(cn) if cn else 0:.0f} |')


if __name__ == '__main__':
    main()
