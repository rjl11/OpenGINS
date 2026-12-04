#!/usr/bin/env python3
"""Bench tool for a u-blox ZED-F9P on a serial port (its USB, or UART1
through an adapter): identify it, back up its configuration, write the
target configuration of plans/gnss-ublox-f9p.md, reset it, and log
NAV-PVT / NAV-HPPOSLLH with optional RTCM from a TCP caster.

Linux only (termios, no pyserial), so it runs on the small build hosts.

  ubx_cfg.py PORT info
  ubx_cfg.py PORT dump --layer flash -o f9p_flash.txt   # u-center format
  ubx_cfg.py PORT apply [--layers ram,bbr,flash] [--dynmodel 4]
  ubx_cfg.py PORT check                                 # RAM vs target
  ubx_cfg.py PORT reset [--mode hw|sw|gnss] [--start hot|warm|cold]
  ubx_cfg.py PORT log -t 600 [--rtcm host:port] [-o raw.ubx] [--csv pvt.csv]

`dump` writes the same text format as u-center's "Receiver Configuration"
save (a MON-VER line, then CFG-VALGET frames in hex), which
ubx_valget_decode.py decodes. `--baud` only matters for a real UART.
"""
import argparse
import os
import select
import socket
import struct
import sys
import termios
import time

SYNC = b'\xb5\x62'

# Target configuration (plans/gnss-ublox-f9p.md, "Firmware impact"). Key IDs
# and types from the HPG 1.51 interface description
# (docs/ublox/u-blox-F9-HPG-1.51_InterfaceDescription_UBXDOC-963802114-13124.pdf).
# Message rates are per navigation epoch: 1 = 10 Hz, 10 = 1 Hz.
TARGET = [
    # UART1: 460800, UBX + NMEA + RTCM in, UBX + NMEA out (NMEA only GSA / GSV).
    ('CFG-UART1-BAUDRATE', 0x40520001, 460800),
    ('CFG-UART1INPROT-UBX', 0x10730001, 1),
    ('CFG-UART1INPROT-NMEA', 0x10730002, 1),
    ('CFG-UART1INPROT-RTCM3X', 0x10730004, 1),
    ('CFG-UART1OUTPROT-UBX', 0x10740001, 1),
    ('CFG-UART1OUTPROT-NMEA', 0x10740002, 1),
    ('CFG-UART1OUTPROT-RTCM3X', 0x10740004, 0),
    # 10 Hz, aligned to GPS time.
    ('CFG-RATE-MEAS', 0x30210001, 100),
    ('CFG-RATE-NAV', 0x30210002, 1),
    ('CFG-RATE-TIMEREF', 0x20210003, 1),
    # GPS + GLONASS + Galileo; BeiDou off for 10 Hz RTK (datasheet Table 2).
    ('CFG-SIGNAL-GPS_ENA', 0x1031001f, 1),
    ('CFG-SIGNAL-GLO_ENA', 0x10310025, 1),
    ('CFG-SIGNAL-GAL_ENA', 0x10310021, 1),
    ('CFG-SIGNAL-BDS_ENA', 0x10310022, 0),
    # Navigation: dynamic model (set by --dynmodel), 10 deg mask, RTK fixed.
    ('CFG-NAVSPG-DYNMODEL', 0x20110021, 4),
    ('CFG-NAVSPG-INFIL_MINELEV', 0x201100a4, 10),
    ('CFG-NAVHPG-DGNSSMODE', 0x20140011, 3),
    # Time pulse: 1 Hz, 100 ms once locked, rising edge, on the GPS second.
    ('CFG-TP-TP1_ENA', 0x10050007, 1),
    ('CFG-TP-PULSE_DEF', 0x20050023, 0),
    ('CFG-TP-PULSE_LENGTH_DEF', 0x20050030, 1),
    ('CFG-TP-PERIOD_TP1', 0x40050002, 1000000),
    ('CFG-TP-PERIOD_LOCK_TP1', 0x40050003, 1000000),
    ('CFG-TP-LEN_TP1', 0x40050004, 0),
    ('CFG-TP-LEN_LOCK_TP1', 0x40050005, 100000),
    ('CFG-TP-POL_TP1', 0x1005000b, 1),
    ('CFG-TP-ALIGN_TO_TOW_TP1', 0x1005000a, 1),
    ('CFG-TP-TIMEGRID_TP1', 0x2005000c, 1),
    ('CFG-TP-USE_LOCKED_TP1', 0x10050009, 1),
    # Messages on UART1 (the Pico) and USB (bench): NAV-PVT and NAV-HPPOSLLH
    # every epoch, NMEA GSA / GSV at 1 Hz, every other NMEA and PUBX message
    # off (whatever an earlier configuration had switched on).
    ('CFG-MSGOUT-UBX_NAV_PVT_UART1', 0x20910007, 1),
    ('CFG-MSGOUT-UBX_NAV_HPPOSLLH_UART1', 0x20910034, 1),
    ('CFG-MSGOUT-NMEA_ID_GSA_UART1', 0x209100c0, 10),
    ('CFG-MSGOUT-NMEA_ID_GSV_UART1', 0x209100c5, 10),
    ('CFG-MSGOUT-NMEA_ID_GGA_UART1', 0x209100bb, 0),
    ('CFG-MSGOUT-NMEA_ID_GLL_UART1', 0x209100ca, 0),
    ('CFG-MSGOUT-NMEA_ID_RMC_UART1', 0x209100ac, 0),
    ('CFG-MSGOUT-NMEA_ID_VTG_UART1', 0x209100b1, 0),
    ('CFG-MSGOUT-NMEA_ID_DTM_UART1', 0x209100a7, 0),
    ('CFG-MSGOUT-NMEA_ID_GBS_UART1', 0x209100de, 0),
    ('CFG-MSGOUT-NMEA_ID_GNS_UART1', 0x209100b6, 0),
    ('CFG-MSGOUT-NMEA_ID_GRS_UART1', 0x209100cf, 0),
    ('CFG-MSGOUT-NMEA_ID_GST_UART1', 0x209100d4, 0),
    ('CFG-MSGOUT-NMEA_ID_RLM_UART1', 0x20910401, 0),
    ('CFG-MSGOUT-NMEA_ID_VLW_UART1', 0x209100e8, 0),
    ('CFG-MSGOUT-NMEA_ID_ZDA_UART1', 0x209100d9, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYP_UART1', 0x209100ed, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYS_UART1', 0x209100f2, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYT_UART1', 0x209100f7, 0),
    ('CFG-INFMSG-NMEA_UART1', 0x20920007, 0),
    ('CFG-MSGOUT-UBX_NAV_PVT_USB', 0x20910009, 1),
    ('CFG-MSGOUT-UBX_NAV_HPPOSLLH_USB', 0x20910036, 1),
    ('CFG-MSGOUT-NMEA_ID_GSA_USB', 0x209100c2, 10),
    ('CFG-MSGOUT-NMEA_ID_GSV_USB', 0x209100c7, 10),
    ('CFG-MSGOUT-NMEA_ID_GGA_USB', 0x209100bd, 0),
    ('CFG-MSGOUT-NMEA_ID_GLL_USB', 0x209100cc, 0),
    ('CFG-MSGOUT-NMEA_ID_RMC_USB', 0x209100ae, 0),
    ('CFG-MSGOUT-NMEA_ID_VTG_USB', 0x209100b3, 0),
    ('CFG-MSGOUT-NMEA_ID_DTM_USB', 0x209100a9, 0),
    ('CFG-MSGOUT-NMEA_ID_GBS_USB', 0x209100e0, 0),
    ('CFG-MSGOUT-NMEA_ID_GNS_USB', 0x209100b8, 0),
    ('CFG-MSGOUT-NMEA_ID_GRS_USB', 0x209100d1, 0),
    ('CFG-MSGOUT-NMEA_ID_GST_USB', 0x209100d6, 0),
    ('CFG-MSGOUT-NMEA_ID_RLM_USB', 0x20910403, 0),
    ('CFG-MSGOUT-NMEA_ID_VLW_USB', 0x209100ea, 0),
    ('CFG-MSGOUT-NMEA_ID_ZDA_USB', 0x209100db, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYP_USB', 0x209100ef, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYS_USB', 0x209100f4, 0),
    ('CFG-MSGOUT-PUBX_ID_POLYT_USB', 0x209100f9, 0),
    ('CFG-INFMSG-NMEA_USB', 0x20920009, 0),
]

KEY_SIZE = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}
# Pause before each CFG-VALGET of the BBR or flash layer: back-to-back reads
# of the flash layer reset an HPG 1.13 receiver (2026-12-04, below).
FLASH_GAP_S = 0.3
LAYER_GET = {'ram': 0, 'bbr': 1, 'flash': 2, 'default': 7}
LAYER_SET = {'ram': 1, 'bbr': 2, 'flash': 4}
BAUDS = {9600: termios.B9600, 38400: termios.B38400, 115200: termios.B115200,
         230400: termios.B230400, 460800: termios.B460800, 921600: termios.B921600}


def checksum(b):
    a = c = 0
    for x in b:
        a = (a + x) & 0xff
        c = (c + a) & 0xff
    return bytes((a, c))


def frame(cls, mid, payload=b''):
    body = bytes((cls, mid)) + struct.pack('<H', len(payload)) + payload
    return SYNC + body + checksum(body)


class Port:
    def __init__(self, path, baud):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        a = termios.tcgetattr(self.fd)
        a[0] = 0                                   # iflag
        a[1] = 0                                   # oflag
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0                                   # lflag
        a[4] = a[5] = BAUDS[baud]
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf = b''

    def write(self, b):
        os.write(self.fd, b)

    def read_some(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            d = os.read(self.fd, 4096)
            self.buf += d
            return d
        return b''

    def frames(self, timeout):
        """Yield (cls, id, payload) of UBX frames, NMEA lines as ('$', line)."""
        end = time.monotonic() + timeout
        while True:
            while True:
                i = self.buf.find(SYNC)
                j = self.buf.find(b'$')
                if j >= 0 and (i < 0 or j < i):
                    k = self.buf.find(b'\n', j)
                    if k < 0:
                        self.buf = self.buf[j:]
                        break
                    yield ('$', self.buf[j:k].strip().decode('ascii', 'replace'), None)
                    self.buf = self.buf[k + 1:]
                    continue
                if i < 0:
                    self.buf = self.buf[-1:]
                    break
                self.buf = self.buf[i:]
                if len(self.buf) < 6:
                    break
                n = struct.unpack_from('<H', self.buf, 4)[0]
                if n > 8192:
                    self.buf = self.buf[2:]
                    continue
                if len(self.buf) < 8 + n:
                    break
                f = self.buf[:8 + n]
                self.buf = self.buf[8 + n:]
                if checksum(f[2:6 + n]) != f[6 + n:]:
                    continue
                yield (f[2], f[3], f[6:6 + n])
            left = end - time.monotonic()
            if left <= 0:
                return
            self.read_some(min(left, 0.2))

    def request(self, cls, mid, payload, want, timeout=2.0, match=None):
        """Send a frame. With `want` (a class/id pair), return the first reply
        of that class/id that passes `match`, or 'nak'; its ACK-ACK is
        ignored, since the receiver sends it before or after the data (a
        CFG-VALGET reply of more than about 64 items came after its ACK).
        Without `want`, return 'ack' or 'nak'. Input already buffered
        (stream output, a late reply to the last request) is dropped first."""
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf = b''
        self.write(frame(cls, mid, payload))
        data = acked = None
        for c, i, p in self.frames(timeout):
            if want and (c, i) == want and (match is None or match(p)):
                data = p
            elif c == 0x05 and p is not None and len(p) >= 2 and (p[0], p[1]) == (cls, mid):
                if i == 0x00:
                    return 'nak'
                if not want:
                    return 'ack'
                acked = True
            # Wait for both the data and its ACK: a new CFG-VALGET of the
            # flash layer sent before the last one's ACK reset the receiver
            # (HPG 1.13, 2026-12-04).
            if data is not None and acked:
                return data
        return data


def monver(port):
    p = port.request(0x0a, 0x04, b'', (0x0a, 0x04))
    if not isinstance(p, bytes):
        sys.exit('no MON-VER reply')
    sw = p[0:30].split(b'\0')[0].decode()
    hw = p[30:40].split(b'\0')[0].decode()
    ext = [p[k:k + 30].split(b'\0')[0].decode() for k in range(40, len(p), 30)]
    return p, sw, hw, ext


def valget(port, layer, keys):
    """All key/value pairs (raw bytes) for `keys` (wildcards allowed)."""
    out, pos = [], 0
    while True:
        if layer in (1, 2):
            time.sleep(FLASH_GAP_S)
        req = struct.pack('<BBH', 0, layer, pos) + b''.join(struct.pack('<I', k) for k in keys)
        p = port.request(0x06, 0x8b, req, (0x06, 0x8b),
                         match=lambda r, pos=pos: len(r) >= 4 and r[1] == layer
                         and struct.unpack_from('<H', r, 2)[0] == pos)
        if not isinstance(p, bytes):
            if p is None:
                print(f'no CFG-VALGET reply for {[hex(k) for k in keys]} at {pos}', file=sys.stderr)
            break  # NAK: nothing (more) in this layer
        out.append(p)
        n, i = 0, 4
        while i + 4 <= len(p):
            k = struct.unpack_from('<I', p, i)[0]
            i += 4 + KEY_SIZE[(k >> 28) & 7]
            n += 1
        if n < 64:
            break
        pos += n
    return out


# The configuration groups of the HPG 1.13 and 1.51 interface descriptions.
GROUPS = [0x003, 0x005, 0x009, 0x011, 0x014, 0x017, 0x021, 0x022, 0x024, 0x025,
          0x031, 0x034, 0x035, 0x036, 0x037, 0x041, 0x051, 0x052, 0x053, 0x064,
          0x065, 0x071, 0x072, 0x073, 0x074, 0x075, 0x076, 0x077, 0x078, 0x079,
          0x07a, 0x091, 0x092, 0x093, 0x0a2, 0x0a3, 0x0a7, 0x0c7, 0x0de, 0x0f6]


def valget_all(port, layer):
    """Every item of the layer, one group wildcard at a time: the all-groups
    wildcard 0x0fffffff repeats its last page once 'position' passes 384
    (seen on HPG 1.13), so it can't be paged through. From RAM and the
    defaults every group 0x001-0x0ff is read, which also gets the
    undocumented groups a u-center save holds. From BBR and flash only the
    documented groups. Reads of the flash layer sent back to back reset an
    HPG 1.13 receiver (no reply, USB gone for 2 s, once it didn't come back
    until replugged; 2026-12-04), so `request` waits for each one's ACK and
    `valget` pauses FLASH_GAP_S before each."""
    groups = range(0x001, 0x100) if layer in (0, 7) else GROUPS
    out = []
    for g in groups:
        out += valget(port, layer, [(g << 16) | 0xffff])
    return out


def pairs(payloads):
    d = {}
    for p in payloads:
        i = 4
        while i + 4 <= len(p):
            k = struct.unpack_from('<I', p, i)[0]
            sz = KEY_SIZE[(k >> 28) & 7]
            d[k] = int.from_bytes(p[i + 4:i + 4 + sz], 'little')
            i += 4 + sz
    return d


def target(dynmodel):
    return [(n, k, dynmodel if n == 'CFG-NAVSPG-DYNMODEL' else v) for n, k, v in TARGET]


def cmd_info(port, a):
    _, sw, hw, ext = monver(port)
    print('SW', sw)
    print('HW', hw)
    for e in ext:
        print('  ', e)


def cmd_dump(port, a):
    raw, _, _, _ = monver(port)
    payloads = valget_all(port, LAYER_GET[a.layer])
    hexs = lambda b: ' '.join(f'{x:02X}' for x in b)
    with open(a.output, 'w') as f:
        f.write('MON-VER - 0A 04 ' + hexs(struct.pack('<H', len(raw)) + raw) + '\n')
        for p in payloads:
            f.write('CFG-VALGET - 06 8B ' + hexs(struct.pack('<H', len(p)) + p) + '\n')
    print(f'{len(pairs(payloads))} keys from the {a.layer} layer -> {a.output}')


def cmd_check(port, a):
    keys = [k for _, k, _ in TARGET]
    have = {}
    for c in range(0, len(keys), 64):  # at most 64 keys per CFG-VALGET
        have.update(pairs(valget(port, LAYER_GET[a.layer], keys[c:c + 64])))
    bad = 0
    for n, k, v in target(a.dynmodel):
        ok = have.get(k) == v
        bad += not ok
        if not ok or a.verbose:
            print(f'{"ok " if ok else "DIFF"} {n} = {have.get(k)} (target {v})')
    print(f'{len(TARGET) - bad} of {len(TARGET)} keys match in {a.layer}')
    return bad


def cmd_apply(port, a):
    layers = 0
    for l in a.layers.split(','):
        layers |= LAYER_SET[l]
    items = target(a.dynmodel)
    # At most 64 items per CFG-VALSET.
    for c in range(0, len(items), 64):
        chunk = items[c:c + 64]
        payload = struct.pack('<BBH', 0, layers, 0)
        for n, k, v in chunk:
            payload += struct.pack('<I', k) + v.to_bytes(KEY_SIZE[(k >> 28) & 7], 'little')
        r = port.request(0x06, 0x8a, payload, None, timeout=3.0)
        print(f'CFG-VALSET {len(chunk)} keys to layers 0x{layers:x}: {r}')
        if r != 'ack':
            sys.exit(1)
    time.sleep(0.5)
    a.layer = 'ram'
    cmd_check(port, a)


def cmd_reset(port, a):
    bbr = {'hot': 0x0000, 'warm': 0x0001, 'cold': 0xffff}[a.start]
    mode = {'hw': 0x00, 'sw': 0x01, 'gnss': 0x02}[a.mode]
    port.write(frame(0x06, 0x04, struct.pack('<HBB', bbr, mode, 0)))
    print(f'CFG-RST sent ({a.mode}, {a.start} start); no ACK is sent for a reset')


def crc24q(b):
    crc = 0
    for x in b:
        crc ^= x << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864cfb
    return crc & 0xffffff


# MSM types the F9P doesn't decode: NavIC (1131-1137). The F9P closes an
# epoch only on the MSM whose multiple-message bit (DF393) is 0; a base that
# sends that bit on a NavIC MSM leaves every epoch open on the F9P, and it
# applies no corrections at all (seen 2026-12-04 with our base).
MSM_DROP = range(1131, 1138)


class MsmFix:
    """Re-frame an RTCM3 byte stream: drop MSM_DROP messages and, when the
    dropped one ended the epoch (DF393 = 0), clear DF393 on the last MSM
    kept. Each MSM is held until the next frame shows whether it ends the
    epoch."""

    def __init__(self):
        self.buf = b''
        self.held = None
        self.dropped = 0

    def feed(self, d):
        self.buf += d
        out = b''
        while True:
            k = self.buf.find(b'\xd3')
            if k < 0:
                self.buf = b''
                break
            self.buf = self.buf[k:]
            if len(self.buf) < 6:
                break
            n = ((self.buf[1] & 3) << 8) | self.buf[2]
            if len(self.buf) < n + 6:
                break
            f, self.buf = self.buf[:n + 6], self.buf[n + 6:]
            if crc24q(f[:-3]) != int.from_bytes(f[-3:], 'big'):
                self.buf = f[1:] + self.buf
                continue
            t = (f[3] << 4) | (f[4] >> 4)
            if 1071 <= t <= 1137:
                last = not (f[9] >> 1) & 1          # DF393 is bit 54 of the message
                if t in MSM_DROP:
                    self.dropped += 1
                    if last and self.held:
                        h = bytearray(self.held[:-3])
                        h[9] &= ~0x02
                        out += bytes(h) + crc24q(h).to_bytes(3, 'big')
                        self.held = None
                    continue
                if self.held:
                    out += self.held
                    self.held = None
                if last:
                    out += f                        # ends the epoch itself
                else:
                    self.held = f
            else:
                if self.held:
                    out += self.held
                    self.held = None
                out += f
        return out


FIX = {0: 'none', 1: 'DR', 2: '2D', 3: '3D', 4: 'GNSS+DR', 5: 'time'}
CARR = {0: '', 1: ' float', 2: ' fixed'}


def cmd_log(port, a):
    sock = None
    if a.rtcm:
        h, p = a.rtcm.rsplit(':', 1)
        sock = socket.create_connection((h, int(p)), timeout=10)
        sock.setblocking(False)
    msmfix = MsmFix() if a.msm_fix else None
    raw = open(a.output, 'wb') if a.output else None
    csv = open(a.csv, 'w') if a.csv else None
    if csv:
        csv.write('t_host,itow_ms,fix,carr,num_sv,lat,lon,h_msl,h_acc,v_acc,s_acc,'
                  'vel_n,vel_e,vel_d,diff_soln,hp_lat,hp_lon,hp_hmsl,hp_hacc,hp_vacc\n')
    stats = {'pvt': 0, 'hp': 0, 'nmea': 0, 'rtcm_bytes': 0, 'fixed': 0, 'float': 0, 'diff': 0}
    pending = {}    # NAV-PVT rows waiting for the epoch's NAV-HPPOSLLH (it comes after)
    rtcm_used = {}  # RXM-RTCM, if enabled: message type -> [used, not used, CRC failed]
    last_print = 0
    t0 = time.monotonic()
    port.buf = b''
    while time.monotonic() - t0 < a.time:
        if sock:
            try:
                d = sock.recv(4096)
                if d:
                    if msmfix:
                        d = msmfix.feed(d)
                    port.write(d)
                    stats['rtcm_bytes'] += len(d)
            except BlockingIOError:
                pass
        before = len(port.buf)
        port.read_some(0.05)
        if raw and len(port.buf) > before:
            raw.write(port.buf[before:])
        for c, i, p in port.frames(0):
            if c == '$':
                stats['nmea'] += 1
            elif (c, i) == (0x01, 0x14) and len(p) >= 36:
                stats['hp'] += 1
                itow = struct.unpack_from('<I', p, 4)[0]
                lon, lat, h, hmsl = struct.unpack_from('<iiii', p, 8)
                lonhp, lathp, hhp, hmslhp = struct.unpack_from('<bbbb', p, 24)
                hacc, vacc = struct.unpack_from('<II', p, 28)
                row = pending.pop(itow, None)
                if csv and row:
                    csv.write(row + f'{lat*1e-7 + lathp*1e-9:.10f},{lon*1e-7 + lonhp*1e-9:.10f},'
                              f'{(hmsl + hmslhp*0.1)*1e-3:.4f},{hacc*1e-4:.4f},{vacc*1e-4:.4f}\n')
            elif (c, i) == (0x02, 0x32) and len(p) >= 8:
                flags, mtype = p[1], struct.unpack_from('<H', p, 6)[0]
                r = rtcm_used.setdefault(mtype, [0, 0, 0])
                r[2 if flags & 1 else (0 if (flags >> 1) & 3 == 2 else 1)] += 1
            elif (c, i) == (0x01, 0x07) and len(p) >= 92:
                stats['pvt'] += 1
                itow = struct.unpack_from('<I', p, 0)[0]
                fix, flags = p[20], p[21]
                carr = (flags >> 6) & 3
                nsv = p[23]
                lon, lat, h, hmsl, hacc, vacc = struct.unpack_from('<iiiiII', p, 24)
                vn, ve, vd = struct.unpack_from('<iii', p, 48)
                sacc = struct.unpack_from('<I', p, 68)[0]
                stats['fixed'] += carr == 2
                stats['float'] += carr == 1
                stats['diff'] += (flags >> 1) & 1
                if csv:
                    for t in [t for t in pending if t < itow]:
                        csv.write(pending.pop(t) + ',,,,\n')  # no HPPOSLLH for that epoch
                    pending[itow] = (f'{time.time():.3f},{itow},{fix},{carr},{nsv},{lat*1e-7:.9f},{lon*1e-7:.9f},'
                                     f'{hmsl*1e-3:.3f},{hacc*1e-3:.3f},{vacc*1e-3:.3f},{sacc*1e-3:.3f},'
                                     f'{vn*1e-3:.3f},{ve*1e-3:.3f},{vd*1e-3:.3f},{(flags >> 1) & 1},')
                now = time.monotonic()
                if now - last_print >= a.every:
                    last_print = now
                    print(f'{now - t0:6.0f} s  {FIX.get(fix, fix)}{CARR.get(carr, "")}  sv {nsv}  '
                          f'hAcc {hacc*1e-3:.3f} vAcc {vacc*1e-3:.3f} m  '
                          f'pvt {stats["pvt"]} hp {stats["hp"]} nmea {stats["nmea"]} rtcm {stats["rtcm_bytes"]} B',
                          flush=True)
    dur = time.monotonic() - t0
    print(f'done: {dur:.0f} s, NAV-PVT {stats["pvt"]} ({stats["pvt"]/dur:.2f} Hz), '
          f'HPPOSLLH {stats["hp"]}, NMEA {stats["nmea"]}, diffSoln {stats["diff"]}, float {stats["float"]}, fixed {stats["fixed"]}, '
          f'RTCM in {stats["rtcm_bytes"]} B')
    for t, (u, n, bad) in sorted(rtcm_used.items()):
        print(f'  RXM-RTCM {t}: used {u}, not used {n}, CRC failed {bad}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('port')
    ap.add_argument('--baud', type=int, default=38400, choices=sorted(BAUDS))
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('info')
    d = sp.add_parser('dump')
    d.add_argument('--layer', default='flash', choices=LAYER_GET)
    d.add_argument('-o', '--output', required=True)
    for name in ('apply', 'check'):
        x = sp.add_parser(name)
        x.add_argument('--dynmodel', type=int, default=4,
                       help='CFG-NAVSPG-DYNMODEL: 0 portable, 2 stationary, 3 pedestrian, '
                            '4 automotive (default), 6-8 airborne')
        x.add_argument('-v', '--verbose', action='store_true')
        if name == 'apply':
            x.add_argument('--layers', default='ram,bbr,flash')
        else:
            x.add_argument('--layer', default='ram', choices=LAYER_GET)
    r = sp.add_parser('reset')
    r.add_argument('--mode', default='hw', choices=['hw', 'sw', 'gnss'])
    r.add_argument('--start', default='hot', choices=['hot', 'warm', 'cold'])
    lg = sp.add_parser('log')
    lg.add_argument('-t', '--time', type=float, default=60)
    lg.add_argument('--rtcm', help='host:port of a raw RTCM3 TCP stream')
    lg.add_argument('--msm-fix', action='store_true',
                    help='drop NavIC MSM and end each epoch on the last MSM kept (MsmFix)')
    lg.add_argument('-o', '--output', help='raw receiver output')
    lg.add_argument('--csv', help='one row per NAV-PVT, with HPPOSLLH')
    lg.add_argument('--every', type=float, default=10, help='status line interval, s')
    a = ap.parse_args()
    port = Port(a.port, a.baud)
    sys.exit({'info': cmd_info, 'dump': cmd_dump, 'apply': cmd_apply, 'check': cmd_check,
              'reset': cmd_reset, 'log': cmd_log}[a.cmd](port, a))


if __name__ == '__main__':
    main()
