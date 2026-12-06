#!/usr/bin/env python3
"""UM980 / UM982 sky check and RTK run, the counterpart of f9p_sky.py.

On the receiver's USB (COM3), with RTCM from a raw TCP stream: logs OBSVMB
at 1 Hz (signals tracked, carrier-locked, C/N0) and BESTNAVB at --rate.
After the warm-up it prints, per system and signal, the satellites and
signals tracked and carrier-locked with the median C/N0, and the solution
counts from BESTNAV. --csv writes the BESTNAV epochs in f9p_rate_ana.py's
CSV format (carr 2 = an INT solution, 1 = FLOAT; h_acc from the lat / lon
sigmas; the age column is the differential age in whole seconds).
--reset reboots the receiver first (RESET: saved configuration, solution
starts over); --cmd sends commands after it (RAM settings such as MODE). Changes nothing saved: COM3 goes to 115200 for the run (no
SAVECONFIG) and a RESET at the end brings back the saved logs and baud.

    python3 um98x_sky.py /dev/ttyUSB0 --rtcm <host>:<port> -t 300 --warmup 60 \
        --rate 10 --reset --csv um982_10Hz.csv
"""
import argparse
import os
import re
import select
import socket
import statistics as st
import struct
import sys
import termios
import time

SYS = {0: 'GPS', 1: 'GLONASS', 2: 'SBAS', 3: 'Galileo', 4: 'BeiDou', 5: 'QZSS', 6: 'NavIC'}
SIG = {
    'GPS': {0: 'L1C/A', 9: 'L2P', 3: 'L1Cp', 11: 'L1Cd', 6: 'L5d', 14: 'L5p', 17: 'L2C'},
    'GLONASS': {0: 'G1', 5: 'G2', 6: 'G3I', 7: 'G3Q'},
    'SBAS': {0: 'L1', 6: 'L5'},
    'Galileo': {1: 'E1B', 2: 'E1C', 12: 'E5a', 17: 'E5b', 18: 'E6B', 22: 'E6C'},
    'BeiDou': {0: 'B1I', 4: 'B1Q', 8: 'B1Cp', 23: 'B1Cd', 5: 'B2Q', 17: 'B2I',
               12: 'B2ap', 28: 'B2ad', 6: 'B3Q', 21: 'B3I', 13: 'B2b'},
    'QZSS': {0: 'L1C/A', 1: 'L1C/B', 3: 'L1Cp', 4: 'L1S', 6: 'L5d', 11: 'L1Cd',
             14: 'L5p', 17: 'L2C', 21: 'L6D', 27: 'L6E'},
    'NavIC': {6: 'L5d', 14: 'L5p'},
}
ORDER = ['GPS', 'GLONASS', 'Galileo', 'BeiDou', 'QZSS', 'NavIC', 'SBAS']
INT = {48, 49, 50}            # L1_INT, WIDE_INT, NARROW_INT
FLOAT = {32, 33, 34}          # L1_FLOAT, IONOFREE_FLOAT, NARROW_FLOAT
DIFF = INT | FLOAT | {17}     # and PSRDIFF
BAUD = {115200: termios.B115200, 230400: termios.B230400, 460800: termios.B460800}

CRC_T = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0xEDB88320 if c & 1 else c >> 1
    CRC_T.append(c)


def crc32(b):
    c = 0
    for x in b:
        c = CRC_T[(c ^ x) & 0xFF] ^ (c >> 8)
    return c


class Port:
    def __init__(self, path):
        self.path, self.fd, self.buf = path, None, b''

    def open(self, baud):
        if self.fd is not None:
            os.close(self.fd)
        self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = BAUD[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buf = b''

    def read(self, secs):
        end = time.monotonic() + secs
        while True:
            r, _, _ = select.select([self.fd], [], [], max(0.0, end - time.monotonic()))
            if r:
                try:
                    self.buf += os.read(self.fd, 65536)
                except BlockingIOError:
                    pass
            if time.monotonic() >= end:
                return

    def cmd(self, c, wait=2.0):
        """Send an ASCII command; return its response text, or None."""
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf = b''
        os.write(self.fd, (c + '\r\n').encode())
        end = time.monotonic() + wait
        pat = rb'\$command,' + re.escape(c.encode()) + rb',response: ([^*]*)\*'
        while time.monotonic() < end:
            self.read(0.1)
            m = re.search(pat, self.buf)
            if m:
                return m.group(1).decode()
        return None

    def ascii(self, c, tag, wait=3.0):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf = b''
        os.write(self.fd, (c + '\r\n').encode())
        end = time.monotonic() + wait
        while time.monotonic() < end:
            self.read(0.2)
            m = re.search(rb'#' + tag + rb'[^\r\n]*\*[0-9a-fA-F]+', self.buf)
            if m:
                return m.group(0).decode(errors='replace')
        return ''

    def frames(self):
        b = self.buf
        while True:
            i = b.find(b'\xaa\x44\xb5')
            if i < 0:
                b = b[-2:]
                break
            b = b[i:]
            if len(b) < 24:
                break
            mid, mlen = struct.unpack_from('<HH', b, 4)
            n = 24 + mlen + 4
            if len(b) < n:
                break
            fr, b = b[:n], b[n:]
            if crc32(fr[:-4]) == struct.unpack_from('<I', fr, n - 4)[0]:
                yield mid, fr
        self.buf = b


def connect(port):
    for b in (115200, 460800, 230400):
        port.open(b)
        if port.ascii('VERSION', b'VERSION', 1.5):
            return b
    sys.exit('no receiver')


def to_115200(port, baud):
    port.cmd('UNLOG COM3')
    if baud != 115200:
        os.write(port.fd, b'CONFIG COM3 115200\r\n')
        time.sleep(0.5)
        port.open(115200)
        if not port.ascii('VERSION', b'VERSION', 3):
            sys.exit('no answer at 115200')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('port')
    ap.add_argument('--rtcm', help='host:port of a raw RTCM3 TCP stream')
    ap.add_argument('-t', '--time', type=float, default=240)
    ap.add_argument('--warmup', type=float, default=60, help='seconds left out of the summary')
    ap.add_argument('--rate', type=float, default=1, help='BESTNAVB rate, Hz')
    ap.add_argument('--reset', action='store_true', help='RESET the receiver first')
    ap.add_argument('--cmd', action='append', default=[],
                    help='command sent after the reset, before logging (RAM only); repeatable')
    ap.add_argument('--csv')
    a = ap.parse_args()

    port = Port(a.port)
    baud = connect(port)
    print(port.ascii('VERSION', b'VERSION').split(';')[-1][:100], f'(COM3 at {baud})', flush=True)
    if a.reset:
        os.write(port.fd, b'RESET\r\n')
        time.sleep(3)
        port.open(baud)
        t = time.monotonic()
        while not port.ascii('VERSION', b'VERSION', 1.0):
            if time.monotonic() - t > 60:
                sys.exit('no answer after RESET')
    to_115200(port, baud)
    for c in a.cmd:
        print(c, '|', port.cmd(c), flush=True)
    port.ascii('CONFIG', b'CONFIG', 2.0)
    m = re.search(r'SIGNALGROUP ([\d ]+)', port.buf.decode(errors='replace'))
    print('signal group', m.group(1).strip() if m else '?', flush=True)
    print('MODE:', port.ascii('MODE', b'MODE').split(';')[-1][:60], flush=True)
    period = 1 / a.rate
    for c in ('OBSVMB COM3 1', f'BESTNAVB COM3 {period:g}'):
        r = port.cmd(c)
        if r != 'OK':
            sys.exit(f'{c}: {r}')

    sock = None
    if a.rtcm:
        h, p = a.rtcm.rsplit(':', 1)
        sock = socket.create_connection((h, int(p)), timeout=10)
        sock.setblocking(False)
    csv = open(a.csv, 'w') if a.csv else None
    if csv:
        csv.write('t_host,itow_ms,fix,carr,num_sv,h_acc,v_acc,diff,corr_age_code,hp_lat,hp_lon,hp_hmsl\n')
    epochs, navs = [], []
    t0 = time.monotonic()
    port.buf = b''
    while time.monotonic() - t0 < a.time:
        if sock:
            try:
                d = sock.recv(4096)
                if d:
                    os.write(port.fd, d)
            except BlockingIOError:
                pass
        port.read(0.02)
        late = time.monotonic() - t0 >= a.warmup
        for mid, fr in port.frames():
            if mid == 12 and late:
                ep = []
                for k in range(struct.unpack_from('<I', fr, 24)[0]):
                    o = 28 + 40 * k
                    prn = struct.unpack_from('<H', fr, o + 2)[0]
                    cn0 = struct.unpack_from('<H', fr, o + 28)[0] / 100.0
                    s = struct.unpack_from('<I', fr, o + 36)[0]
                    sysn = SYS.get((s >> 16) & 7, '?')
                    sig = SIG.get(sysn, {}).get((s >> 21) & 0x1F, 's%d' % ((s >> 21) & 0x1F))
                    if sysn == 'GPS' and sig == 'L2P' and (s >> 26) & 1:
                        sig = 'L2C'
                    ep.append((sysn, prn, sig, cn0, (s >> 10) & 1))
                epochs.append(ep)
            elif mid == 2118:
                tow = struct.unpack_from('<I', fr, 12)[0]
                H = 24
                ps, pt = struct.unpack_from('<II', fr, H)
                lat, lon, hgt = struct.unpack_from('<ddd', fr, H + 8)
                slat, slon, shgt = struct.unpack_from('<fff', fr, H + 40)
                age = struct.unpack_from('<f', fr, H + 56)[0]
                ntr, nsol, _, nmulti = struct.unpack_from('<BBBB', fr, H + 64)
                carr = 2 if pt in INT else 1 if pt in FLOAT else 0
                if late:
                    navs.append((carr, ntr, nsol, nmulti))
                if csv:
                    csv.write(f'{time.time():.3f},{tow},{0 if pt == 0 else 3},{carr},{nsol},'
                              f'{(slat ** 2 + slon ** 2) ** 0.5:.4f},{shgt:.4f},{int(pt in DIFF)},'
                              f'{int(age)},{lat:.10f},{lon:.10f},{hgt:.4f}\n')
    if csv:
        csv.close()
    port.cmd('UNLOG COM3')
    os.write(port.fd, b'RESET\r\n')   # back to the saved logs and baud rate
    if not epochs:
        sys.exit('no OBSVMB after the warm-up')
    n = len(epochs)
    print(f'{n} epochs after a {a.warmup:.0f} s warm-up; RTK fixed {sum(1 for x in navs if x[0] == 2)} / '
          f'float {sum(1 for x in navs if x[0] == 1)} of {len(navs)} BESTNAV epochs; satellites tracked '
          f'{st.mean(x[1] for x in navs):.1f}, used {st.mean(x[2] for x in navs):.1f}, '
          f'used on more than one band {st.mean(x[3] for x in navs):.1f}. Counts are means per epoch.')
    print('| System | Signal | Satellites tracked | Signals tracked | Carrier locked | C/N0 median dB-Hz |')
    print('|---|---|---|---|---|---|')
    for g in ORDER:
        sigs = sorted({r[2] for e in epochs for r in e if r[0] == g})
        if not sigs:
            continue
        sv = [len({r[1] for r in e if r[0] == g}) for e in epochs]
        print(f'| **{g}** | all | {st.mean(sv):.1f} | | | |')
        for s in sigs:
            tr = [sum(1 for r in e if r[0] == g and r[2] == s) for e in epochs]
            lk = [sum(1 for r in e if r[0] == g and r[2] == s and r[4]) for e in epochs]
            cn = [r[3] for e in epochs for r in e if r[0] == g and r[2] == s]
            print(f'| | {s} | | {st.mean(tr):.1f} | {st.mean(lk):.1f} | {st.median(cn):.0f} |')


if __name__ == '__main__':
    main()
