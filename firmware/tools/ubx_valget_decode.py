#!/usr/bin/env python3
"""Decode u-blox F9 configuration dumps (u-center "Receiver Configuration"
.txt files, as AgOpenGPS and AOGConfigOMatic ship them) into key names and
values, using the key table of a u-blox interface description.

A dump holds one MON-VER line and then CFG-VALGET replies in hex, e.g.

  MON-VER - 0A 04 DC 00 45 58 54 ...
  CFG-VALGET - 06 8B 6C 01 01 00 00 00 01 00 01 10 00 ...

The key table comes from the interface description PDF for the receiver's
firmware (docs/ublox/u-blox-F9-HPG-*_InterfaceDescription_*.pdf), read with
pdftotext -raw (poppler; Git for Windows has it in /mingw64/bin), or from
a text file already made that way. A dump from u-center also carries keys
the interface description doesn't list; they are counted, and shown in hex
with --all.

  ubx_valget_decode.py --keys IFDESC.pdf DUMP.txt
  ubx_valget_decode.py --keys IFDESC.pdf A.txt B.txt C.txt   # side by side
  ubx_valget_decode.py --keys IFDESC.pdf --diff A.txt B.txt  # only differences
  ubx_valget_decode.py --keys IFDESC.pdf --grep 'UART1|RATE' DUMP.txt

Several files print as one table, a column per file, in the order of the
first file's keys. CFG-MSGOUT keys that are 0 in every file are left out
unless --all is given (a dump holds hundreds of them).
"""
import argparse
import re
import struct
import subprocess
import sys

# Key size from bits 30..28 of the key ID (interface description,
# "Configuration interface", key ID layout).
SIZE = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}

KEY_RE = re.compile(r'^(CFG-[A-Z0-9_]+-[A-Z0-9_]+) 0x([0-9a-f]{8}) '
                    r'(U1|U2|U4|U8|I1|I2|I4|I8|E1|E2|E4|X1|X2|X4|X8|L|R4|R8)\b')


def load_keys(path):
    """Key ID -> (name, type) from the interface description."""
    if path.lower().endswith('.pdf'):
        text = subprocess.run(['pdftotext', '-raw', path, '-'], check=True,
                              capture_output=True).stdout.decode('utf-8', 'replace')
    else:
        with open(path, encoding='utf-8', errors='replace') as f:
            text = f.read()
    keys = {}
    for line in text.splitlines():
        m = KEY_RE.match(line)
        if m:
            # The first entry is the item's own table; later ones (defaults
            # table) carry the same ID and type.
            keys.setdefault(int(m.group(2), 16), (m.group(1), m.group(3)))
    if not keys:
        sys.exit(f'{path}: no configuration keys found (needs pdftotext -raw text)')
    return keys


def value(raw, size, typ):
    """Format a value by its type from the key table."""
    b = raw.to_bytes(size, 'little')
    if typ == 'L':
        return str(raw)
    if typ.startswith('I'):
        return str(int.from_bytes(b, 'little', signed=True))
    if typ == 'R4':
        return f'{struct.unpack("<f", b)[0]:g}'
    if typ == 'R8':
        return f'{struct.unpack("<d", b)[0]:g}'
    if typ.startswith('X'):
        return f'0x{raw:0{size * 2}x}'
    return str(raw)


def read_dump(path, keys):
    """Return (MON-VER strings, ordered {name: value}, unknown count)."""
    monver, items, unknown = [], {}, 0
    with open(path, encoding='utf-8', errors='replace') as f:
        for n, line in enumerate(f, 1):
            parts = line.split(' - ', 1)
            if len(parts) < 2:
                continue
            tag = parts[0].strip()
            try:
                b = bytes.fromhex(parts[1].strip())
            except ValueError:
                sys.exit(f'{path}:{n}: not a hex line')
            if tag == 'MON-VER':
                monver = [s.decode('ascii', 'replace') for s in b[4:].split(b'\0') if s]
                continue
            if tag != 'CFG-VALGET':
                print(f'{path}:{n}: {tag} skipped', file=sys.stderr)
                continue
            # 06 8B, length (2), then version, layer, position (2), key/value pairs.
            if b[:2] != b'\x06\x8b':
                sys.exit(f'{path}:{n}: not a CFG-VALGET frame')
            length = int.from_bytes(b[2:4], 'little')
            p = b[4:4 + length]
            i = 4
            while i + 4 <= len(p):
                k = struct.unpack_from('<I', p, i)[0]
                i += 4
                size = SIZE.get((k >> 28) & 7)
                if size is None or i + size > len(p):
                    sys.exit(f'{path}:{n}: bad key 0x{k:08x} at byte {i}')
                raw = int.from_bytes(p[i:i + size], 'little')
                i += size
                if k in keys:
                    name, typ = keys[k]
                    items[name] = value(raw, size, typ)
                else:
                    unknown += 1
                    items[f'?0x{k:08x}'] = f'0x{raw:0{size * 2}x}'
    return monver, items, unknown


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--keys', required=True,
                    help='interface description PDF, or its pdftotext -raw text')
    ap.add_argument('--all', action='store_true',
                    help='also show undocumented keys and all-zero CFG-MSGOUT keys')
    ap.add_argument('--diff', action='store_true',
                    help='only keys whose value differs between the files')
    ap.add_argument('--grep', help='only keys whose name matches this regex')
    ap.add_argument('dumps', nargs='+')
    a = ap.parse_args()

    keys = load_keys(a.keys)
    dumps = [read_dump(p, keys) for p in a.dumps]
    for path, (monver, items, unknown) in zip(a.dumps, dumps):
        print(f'# {path}: {len(items)} keys, {unknown} not in the key table')
        if monver:
            print('#   MON-VER: ' + ', '.join(monver))

    names = list(dumps[0][1])
    for _, items, _ in dumps[1:]:
        names += [k for k in items if k not in names]
    pat = re.compile(a.grep) if a.grep else None
    for name in names:
        vals = [d[1].get(name, '-') for d in dumps]
        if name.startswith('?') and not a.all:
            continue
        if (name.startswith('CFG-MSGOUT-') and not a.all
                and all(v in ('0', '-') for v in vals)):
            continue
        if pat and not pat.search(name):
            continue
        if a.diff and len(set(vals)) < 2:
            continue
        print(name, *vals, sep='\t')


if __name__ == '__main__':
    main()
