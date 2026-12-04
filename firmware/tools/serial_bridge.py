#!/usr/bin/env python3
"""Bench bridge between two serial ports, for a receiver on a host's USB
and the Pico's UART1 behind a Debug Probe's UART (plans/gnss-ublox-f9p.md,
"Bench results"). A ZED-F9P's USB port ignores the baud rate and has its
own message list (the same as UART1's in our configuration), so the Pico
finds it at 460800 as if it were on UART1. Counts bytes each way every 10 s.
Linux only (termios).

  serial_bridge.py RECEIVER_TTY PROBE_TTY [probe baud, default 460800]
"""
import os
import select
import sys
import termios
import time

B = {460800: termios.B460800, 38400: termios.B38400, 115200: termios.B115200}


def raw(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0
    a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0
    a[4] = a[5] = B[baud]
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def main():
    baud = int(sys.argv[3]) if len(sys.argv) > 3 else 460800
    f9p, probe = raw(sys.argv[1], 460800), raw(sys.argv[2], baud)
    n_up = n_down = 0
    t_next = time.monotonic() + 10
    while True:
        r, _, _ = select.select([f9p, probe], [], [], 1.0)
        for src, dst in ((f9p, probe), (probe, f9p)):
            if src in r:
                d = os.read(src, 4096)
                if not d:
                    continue
                v = memoryview(d)
                while v:
                    try:
                        k = os.write(dst, v)
                        v = v[k:]
                    except BlockingIOError:
                        select.select([], [dst], [], 0.1)
                if src == f9p:
                    n_down += len(d)
                else:
                    n_up += len(d)
        if time.monotonic() >= t_next:
            t_next += 10
            print(f'{time.strftime("%H:%M:%S")} F9P->Pico {n_down} B  Pico->F9P {n_up} B', flush=True)


if __name__ == '__main__':
    main()
