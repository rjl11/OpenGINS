#!/usr/bin/env python3
"""F9P update rate / constellation test with RTCM (bench, Linux host).

For each configuration: set rate and constellations in RAM only, restart
GNSS (controlled GNSS-only reset, keeps RAM config), then log NAV-PVT,
NAV-HPPOSLLH and MON-SYS (1 Hz) with RTCM from the base for a fixed time.
Writes <tag>.csv per run and prints one summary line per run.
Uses ubx_cfg.py (same folder) for the port, framing, MsmFix and VALSET.
Nothing is saved on the receiver (RAM only): a hardware reset afterwards
(`ubx_cfg.py PORT reset`) brings back the configuration in flash.
Results and method: plans/gnss-ublox-f9p.md, "Update rate and constellations".
Usage: f9p_rate_test.py PORT RTCM_HOST:PORT SECONDS [tags...]
then:  f9p_rate_ana.py *.csv
"""
import socket
import struct
import sys
import time

import ubx_cfg as u

K = {
    'RATE_MEAS': 0x30210001, 'RATE_NAV': 0x30210002,
    'GPS': 0x1031001f, 'GLO': 0x10310025, 'GAL': 0x10310021, 'BDS': 0x10310022,
    'MON_SYS_USB': 0x209106a0,
}

# tag: (meas ms, systems, msm fix)
CONFIGS = {
    'A_3sys_10Hz': (100, 'GPS GLO GAL', True),
    'B_4sys_8Hz': (125, 'GPS GLO GAL BDS', True),
    'C_4sys_10Hz': (100, 'GPS GLO GAL BDS', True),
    'D_GPSGAL_15Hz': (67, 'GPS GAL', True),
    'E_GPSGAL_10Hz': (100, 'GPS GAL', True),
    'F_4sys_5Hz': (200, 'GPS GLO GAL BDS', True),
    'G_3sys_10Hz_nofix': (100, 'GPS GLO GAL', False),
    # The CDMA systems only: no GLONASS (FDMA, one frequency per satellite).
    'H_GPSGALBDS_10Hz': (100, 'GPS GAL BDS', True),
    # The fastest rates. GPS can't be switched off (CFG-VALSET is refused
    # without it), and 40 ms is the shortest period accepted (25 ms refused).
    'I_GPSGAL_20Hz': (50, 'GPS GAL', True),
    'J_GPSGAL_25Hz': (40, 'GPS GAL', True),
}


def valset_ram(port, items):
    payload = struct.pack('<BBH', 0, 1, 0)
    for k, v in items:
        payload += struct.pack('<I', k) + v.to_bytes(u.KEY_SIZE[(k >> 28) & 7], 'little')
    r = port.request(0x06, 0x8a, payload, None, timeout=3.0)
    if r != 'ack':
        sys.exit(f'CFG-VALSET {r}')


def run(path, rtcm, secs, tag):
    meas, systems, fix = CONFIGS[tag]
    port = u.Port(path, 38400)
    on = systems.split()
    valset_ram(port, [(K['RATE_MEAS'], meas), (K['RATE_NAV'], 1), (K['MON_SYS_USB'], int(round(1000 / meas)))]
               + [(K[s], int(s in on)) for s in ('GPS', 'GLO', 'GAL', 'BDS')])
    time.sleep(0.5)
    # Controlled GNSS-only reset, hot start: RTK starts over, RAM config kept.
    port.write(u.frame(0x06, 0x04, struct.pack('<HBB', 0x0000, 0x02, 0)))
    time.sleep(1.0)
    h, p = rtcm.rsplit(':', 1)
    sock = socket.create_connection((h, int(p)), timeout=10)
    sock.setblocking(False)
    msm = u.MsmFix() if fix else None
    csv = open(f'{tag}.csv', 'w')
    csv.write('t_host,itow_ms,fix,carr,num_sv,h_acc,v_acc,diff,corr_age_code,hp_lat,hp_lon,hp_hmsl\n')
    pend = {}
    cpu = []
    t0 = time.monotonic()
    rtcm_t0 = None
    port.buf = b''
    while time.monotonic() - t0 < secs:
        try:
            d = sock.recv(4096)
            if d:
                if rtcm_t0 is None:
                    rtcm_t0 = time.monotonic() - t0
                port.write(msm.feed(d) if msm else d)
        except BlockingIOError:
            pass
        port.read_some(0.02)
        for c, i, pl in port.frames(0):
            if (c, i) == (0x01, 0x07) and len(pl) >= 92:
                itow = struct.unpack_from('<I', pl, 0)[0]
                fixt, flags = pl[20], pl[21]
                nsv = pl[23]
                hacc, vacc = struct.unpack_from('<II', pl, 40)
                flags3 = struct.unpack_from('<H', pl, 78)[0]
                pend[itow] = (f'{time.time():.3f},{itow},{fixt},{(flags >> 6) & 3},{nsv},'
                              f'{hacc*1e-3:.4f},{vacc*1e-3:.4f},{(flags >> 1) & 1},{(flags3 >> 1) & 0xf},')
            elif (c, i) == (0x01, 0x14) and len(pl) >= 36:
                itow = struct.unpack_from('<I', pl, 4)[0]
                lon, lat, hh, hmsl = struct.unpack_from('<iiii', pl, 8)
                lonhp, lathp, hhp, hmslhp = struct.unpack_from('<bbbb', pl, 24)
                row = pend.pop(itow, None)
                if row:
                    csv.write(row + f'{lat*1e-7 + lathp*1e-9:.10f},{lon*1e-7 + lonhp*1e-9:.10f},'
                              f'{(hmsl + hmslhp*0.1)*1e-3:.4f}\n')
            elif (c, i) == (0x0a, 0x39) and len(pl) >= 5:
                cpu.append((pl[2], pl[3], pl[4]))
    csv.close()
    sock.close()
    os_cpu = [x[0] for x in cpu]
    print(f'{tag}: rtcm from {rtcm_t0 if rtcm_t0 is not None else -1:.1f} s, MON-SYS {len(cpu)}, '
          f'cpuLoad median {sorted(os_cpu)[len(os_cpu)//2] if os_cpu else -1} max {max(os_cpu) if os_cpu else -1} '
          f'cpuLoadMax {cpu[-1][1] if cpu else -1} mem {cpu[-1][2] if cpu else -1}', flush=True)


if __name__ == '__main__':
    path, rtcm, secs = sys.argv[1], sys.argv[2], float(sys.argv[3])
    for tag in sys.argv[4:] or list(CONFIGS):
        run(path, rtcm, secs, tag)
