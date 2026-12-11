"""Turn the THUMB block the camera app prints into a PNG (8-bit grey), optionally stretched.

    python tools/thumb_from_log.py log.txt thumb.png [--stretch]
"""
import struct
import sys
import zlib


def png_grey(path, w, h, rows):
    raw = b"".join(b"\x00" + bytes(r) for r in rows)
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)))
        f.write(chunk(b"IDAT", zlib.compress(raw, 9)))
        f.write(chunk(b"IEND", b""))


def main():
    src, dst = sys.argv[1], sys.argv[2]
    stretch = "--stretch" in sys.argv
    w = h = None
    rows = []
    with open(src, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if line.startswith("THUMB END"):
                break
            if line.startswith("THUMB "):
                _, w, h = line.split()
                w, h, rows = int(w), int(h), []
            elif w and line.startswith("T") and " " in line:
                hexrow = line.split(" ", 1)[1]
                rows.append(list(bytes.fromhex(hexrow[: 2 * w])))
    if not rows:
        sys.exit("no THUMB block found")
    lo = min(min(r) for r in rows)
    hi = max(max(r) for r in rows)
    print(f"{w}x{len(rows)}, values {lo}..{hi}")
    if stretch and hi > lo:
        rows = [[(v - lo) * 255 // (hi - lo) for v in r] for r in rows]
    png_grey(dst, w, len(rows), rows)


if __name__ == "__main__":
    main()
