"""Receive the camera's flow_link frames on UDP and play the Pico's side of the clock sync.

    python tools/flow_udp_listen.py [seconds] [--cam IP] [--port 5800] [--focal 467]

With --cam it sends the clock sync request first; the camera then sends its frames to this PC
(unicast), which a PC firewall lets in as replies. Without it, it waits for broadcast frames.

Every second: frames received, rate, CRC or format errors, frames with FLOW_F_VALID, the mean
displacement (back in pixels, x focal), n_tracked, frame_seq gaps; and a FLOW_MSG_TIME_REQ to the
camera with the round trip and turnaround of its reply. The frame format is the repo's
common/flow_link.h, which components/flow includes.
"""
import argparse
import socket
import struct
import time

SYNC = b"\xf7\x10"
VERSION = 1
MSG_FLOW, MSG_TIME_REQ, MSG_TIME_RESP = 1, 2, 3


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def check(frame):
    """Returns (type, payload) or None."""
    if len(frame) < 7 or frame[:2] != SYNC or frame[2] != VERSION:
        return None
    n = frame[4]
    if len(frame) != 5 + n + 2:
        return None
    if crc16(frame[2:5 + n]) != struct.unpack_from("<H", frame, 5 + n)[0]:
        return None
    return frame[3], frame[5:5 + n]


def encode(type_, payload):
    body = bytes([VERSION, type_, len(payload)]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("seconds", nargs="?", type=float, default=15)
    ap.add_argument("--cam", help="the camera's IP address: ask it for frames with a clock sync request")
    ap.add_argument("--port", type=int, default=5800)
    ap.add_argument("--focal", type=float, default=467.0)
    a = ap.parse_args()

    # Self-check against the header's example frame before trusting the decoder.
    ex = bytes.fromhex("f71001011ce803000015cd5b07050d00000ad7233c6f1203bb6f12033a57000c058ee4")
    assert check(ex) is not None, "decoder disagrees with flow_link.h's example frame"

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", a.port))
    s.settimeout(0.05)
    print(f"listening on UDP {a.port} for {a.seconds:.0f} s")

    t_end = time.time() + a.seconds
    t_rep = time.time()
    cam = (a.cam, a.port) if a.cam else None
    req_seq, req_sent = 0, {}
    if cam:
        req_seq = 1
        req_sent[1] = time.perf_counter()
        s.sendto(encode(MSG_TIME_REQ, struct.pack("<I", 1)), cam)
    stats = dict(n=0, bad=0, valid=0, gaps=0, dx=0.0, dy=0.0, ntr=0)
    last_seq = None
    rtts = []
    while time.time() < t_end:
        try:
            data, src = s.recvfrom(256)
        except socket.timeout:
            data = None
        now = time.perf_counter()
        if data:
            r = check(data)
            if r is None:
                stats["bad"] += 1
            else:
                t, p = r
                if t == MSG_FLOW and len(p) == 28:
                    cam = src
                    seq, pt, pdt, dx, dy, sd, ntr, exp, fl = struct.unpack("<IIIfffHBB", p)
                    stats["n"] += 1
                    if last_seq is not None and seq != last_seq + 1:
                        stats["gaps"] += 1
                    last_seq = seq
                    if fl & 1:
                        stats["valid"] += 1
                        stats["dx"] += dx * a.focal
                        stats["dy"] += dy * a.focal
                        stats["ntr"] += ntr
                elif t == MSG_TIME_RESP and len(p) == 16:
                    seq, turn, unit_rx = struct.unpack("<IIQ", p)
                    if seq in req_sent:
                        rtts.append(((now - req_sent.pop(seq)) * 1e6, turn, unit_rx))
        if time.time() - t_rep >= 1.0:
            el = time.time() - t_rep
            v = max(stats["valid"], 1)
            line = (f"{stats['n'] / el:6.1f} frames/s, bad {stats['bad']}, valid {stats['valid']}, "
                    f"seq gaps {stats['gaps']} | mean disp {stats['dx'] / v:+.3f} {stats['dy'] / v:+.3f} px, "
                    f"n {stats['ntr'] / v:.0f}")
            if rtts:
                rt, turn, unit_rx = rtts[-1]
                line += f" | sync: round trip {rt:.0f} us, unit turnaround {turn} us, unit clock {unit_rx / 1e6:.3f} s"
            elif cam:
                line += " | sync: no reply yet"
            print(line, flush=True)
            stats = dict(n=0, bad=0, valid=0, gaps=0, dx=0.0, dy=0.0, ntr=0)
            t_rep = time.time()
            if cam:  # one clock sync request a second, as the Pico would send
                req_seq += 1
                req_sent[req_seq] = time.perf_counter()
                s.sendto(encode(MSG_TIME_REQ, struct.pack("<I", req_seq)), cam)
    if rtts:
        r = sorted(x[0] for x in rtts)
        print(f"clock sync: {len(rtts)} replies, round trip min {r[0]:.0f} median {r[len(r) // 2]:.0f} "
              f"max {r[-1]:.0f} us")
    elif cam:
        print("clock sync: no replies")
    else:
        print("no flow frames received")


if __name__ == "__main__":
    main()
