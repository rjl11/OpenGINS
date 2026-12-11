"""Reset the board and save its serial output until the benchmark prints "done".

    python tools/capture.py COM9 results.txt [timeout_s] [baud]
"""
import sys
import time

import serial

port, out = sys.argv[1], sys.argv[2]
timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 900
baud = int(sys.argv[4]) if len(sys.argv) > 4 else 115200

with serial.Serial(port, baud, timeout=1) as s, open(out, "w", encoding="utf-8") as f:
    # EN low via RTS with IO0 high (DTR off): a normal reset into the app.
    s.dtr = False
    s.rts = True
    time.sleep(0.1)
    s.rts = False
    t_end = time.time() + timeout
    while time.time() < t_end:
        line = s.readline().decode("utf-8", "replace")
        if not line:
            continue
        f.write(line)
        f.flush()
        print(line, end="", flush=True)
        if line.strip() == "done":
            break
    else:
        sys.exit("timeout before 'done'")
