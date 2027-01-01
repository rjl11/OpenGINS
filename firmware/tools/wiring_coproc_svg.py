"""Generate docs/wiring-coproc.svg: the two-board unit of plans/coprocessor-split.md.

A plain Pico 2 as the main unit (TM210, UM982 COM1 and PPS, microSD) and a Pico 2 W as
the network coprocessor with the W5500, joined by the UART link. The main
unit's pins are those of firmware/app/board_pins.h, the coprocessor's those of
firmware/coproc_pico/board_pins.h. The pins are hard-coded below; update both
when either changes.

With --full it also draws the BMP581, the TF-Luna (rodless pole) and the wheel
speed input (docs/wiring-coproc-full.svg).

Run from the repo root:
  python firmware/tools/wiring_coproc_svg.py docs/wiring-coproc.svg
  python firmware/tools/wiring_coproc_svg.py --full docs/wiring-coproc-full.svg
"""
import itertools
import sys

FULL = "--full" in sys.argv
OUT = [x for x in sys.argv[1:] if x != "--full"][0]
W = 1660
OX = 40
P = 30                      # header pin pitch in the drawing
Y0 = 200                    # y of the main unit's pin 1 / pin 40
MX0, MX1 = 470, 630         # main board edges
CX0, CX1 = 1010, 1170       # coprocessor board edges
PAD = 12

C = dict(
    tm="#2563eb", um="#9333ea", v5="#dc2626", v3="#ea580c", gnd="#111827", ink="#1f2937",
    mute="#6b7280", board="#0b6b3a", board_edge="#064e2a", pad="#e5c55a", box="#f8fafc",
    sd="#0d9488", link="#0369a1", ctl="#b45309", eth="#be185d", bmp="#15803d", lidar="#7c3aed",
    spd="#be185d",
)

out = []
a = out.append

LEFT = {1: "GP0", 2: "GP1", 3: "GND", 4: "GP2", 5: "GP3", 6: "GP4", 7: "GP5", 8: "GND", 9: "GP6",
        10: "GP7", 11: "GP8", 12: "GP9", 13: "GND", 14: "GP10", 15: "GP11", 16: "GP12", 17: "GP13",
        18: "GND", 19: "GP14", 20: "GP15"}
RIGHT = {40: "VBUS", 39: "VSYS", 38: "GND", 37: "3V3_EN", 36: "3V3(OUT)", 35: "ADC_VREF", 34: "GP28",
         33: "GND", 32: "GP27", 31: "GP26", 30: "RUN", 29: "GP22", 28: "GND", 27: "GP21", 26: "GP20",
         25: "GP19", 24: "GP18", 23: "GND", 22: "GP17", 21: "GP16"}


class Board:
    def __init__(self, x0, x1, y_pin1, name, used):
        self.x0, self.x1, self.y1, self.name, self.used = x0, x1, y_pin1, name, used
        self.lx, self.rx = x0 + PAD, x1 - PAD

    def y(self, pin):
        return self.y1 + ((pin - 1) if pin <= 20 else (40 - pin)) * P

    def x(self, pin):
        return self.lx if pin <= 20 else self.rx

    def draw(self):
        by0, by1 = self.y1 - 62, self.y(20) + 50
        a(f'<rect x="{self.x0}" y="{by0}" width="{self.x1 - self.x0}" height="{by1 - by0}" rx="10" '
          f'fill="{C["board"]}" stroke="{C["board_edge"]}" stroke-width="2"/>')
        a(f'<rect x="{(self.x0 + self.x1) / 2 - 26}" y="{by0 - 14}" width="52" height="30" rx="4" '
          f'fill="#c7ccd1" stroke="#8a9096"/>')
        text((self.x0 + self.x1) / 2, by0 + 34, self.name, 13, "middle", "#ffffff", "bold")
        for pin, name in list(LEFT.items()) + list(RIGHT.items()):
            on = pin in self.used
            y, x = self.y(pin), self.x(pin)
            a(f'<circle cx="{x}" cy="{y}" r="6.5" fill="{C["pad"] if on else "#9fb5a8"}" '
              f'stroke="#7a6420" stroke-width="1"/>')
            col, wt = ("#ffffff", "bold") if on else ("#a7c4b3", "normal")
            if pin <= 20:
                text(x + 12, y + 4, name, 11, "start", col, wt)
                NUMS.append((self.x0 - 8, y + 4, str(pin), "end"))
            else:
                text(x - 12, y + 4, name, 11, "end", col, wt)
                NUMS.append((self.x1 + 8, y + 4, str(pin), "start"))


def text(x, y, s, size=12, anchor="start", fill=C["ink"], weight="normal", extra=""):
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    a(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
      f'fill="{fill}" font-weight="{weight}" {extra}>{s}</text>')


def wire(points, color, width=2.6):
    d = " ".join(f"{x},{y}" for x, y in points)
    a(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
      f'stroke-linecap="round" stroke-linejoin="round"/>')


def arrow(x, y, color, direction):  # chevron on a horizontal wire, "r" or "l"
    s = 6 if direction == "r" else -6
    a(f'<path d="M{x - s},{y - 5} L{x + s},{y} L{x - s},{y + 5}" fill="none" '
      f'stroke="{color}" stroke-width="2.2" stroke-linejoin="round"/>')


def flag(x, y, label, color, side="l"):
    """Power net flag; x,y = wire end. side 'l' puts the flag to the left."""
    w = 9 + 7.2 * len(label)
    tip = x - 8 if side == "l" else x + 8
    if side == "l":
        a(f'<path d="M{tip - w},{y - 10} H{tip} L{x},{y} L{tip},{y + 10} H{tip - w} Z" fill="{color}"/>')
        text(tip - w / 2, y + 4, label, 11.5, "middle", "#fff", "bold")
    else:
        a(f'<path d="M{x},{y} L{tip},{y - 10} H{tip + w} V{y + 10} H{tip} Z" fill="{color}"/>')
        text(tip + w / 2, y + 4, label, 11.5, "middle", "#fff", "bold")


def netlabel(x, y, label, color, side="l"):
    w = 10 + 6.6 * len(label)
    x0 = x - w if side == "l" else x
    a(f'<rect x="{x0}" y="{y - 9}" width="{w}" height="18" rx="4" fill="{color}"/>')
    text(x0 + w / 2, y + 4, label, 10, "middle", "#fff", "bold")


def box(x0, y0, x1, y1, title, sub, color):
    a(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" rx="8" '
      f'fill="{C["box"]}" stroke="{color}" stroke-width="2"/>')
    a(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="26" rx="8" fill="{color}"/>')
    a(f'<rect x="{x0}" y="{y0 + 16}" width="{x1 - x0}" height="10" fill="{color}"/>')
    text((x0 + x1) / 2, y0 + 18, title, 13, "middle", "#fff", "bold")
    for i, line in enumerate(sub or []):
        text((x0 + x1) / 2, y1 - 10 - 14 * (len(sub) - 1 - i), line, 10.5, "middle", C["mute"])


def pinlabel(x, y, s, anchor):
    text(x, y + 4, s, 11, anchor, C["ink"], "bold")


NUMS = []
MAIN_USED = {1, 2, 3, 6, 7, 8, 9, 12, 19, 20, 21, 22, 23, 24, 25, 26, 27, 34, 36, 38, 40}
if FULL:
    MAIN_USED |= {4, 5, 10, 16, 17}
main = Board(MX0, MX1, Y0, "Pico 2 (main)", MAIN_USED)
# The coprocessor sits lower, so that its link pins (left header, top) face the
# main unit's link pins (right header, bottom). Half a pin pitch lower still, so
# that no link wire's horizontal run lies on the line of another's.
co = Board(CX0, CX1, main.y(27) + P // 2, "Pico 2 W (coprocessor)",
           {1, 2, 3, 4, 5, 6, 7, 14, 15, 16, 17, 19, 20, 30, 36, 38, 39})

a(f'<g transform="translate({OX},0)">')
text(-20, 42, "OpenGINS: Pico 2 main unit + Pico 2 W network coprocessor (bench layout"
     + (", all sensors)" if FULL else ")"), 22, weight="bold")
text(-20, 64, "plans/coprocessor-split.md. Pins from firmware/app/board_pins.h (main unit) and "
     "firmware/coproc_pico/board_pins.h (coprocessor). Boards viewed from the top, USB at the top.",
     12, fill=C["mute"])
text(-20, 82, "Physical header pin numbers in grey.", 12, fill=C["mute"])
main.draw()
co.draw()

# ---------------- TM210 IMU (main UART0) ----------------
TX0, TX1 = 170, 370
box(TX0, main.y(1) - 40, TX1, main.y(3) + 22, "TM210 IMU", None, C["tm"])
text((TX0 + TX1) / 2, main.y(3) + 16, "PH2.0-5 connector", 10, "middle", C["mute"])
for pin, lab, d in [(1, "RXD", "l"), (2, "TXD", "r"), (3, "GND", None)]:
    y = main.y(pin)
    col = C["gnd"] if lab == "GND" else C["tm"]
    wire([(TX1, y), (main.lx, y)], col)
    pinlabel(TX1 - 8, y, lab, "end")
    if d:
        arrow(430, y, col, d)
text(420, main.y(1) - 7, "UART0 TX", 10, "middle", C["tm"])
text(420, main.y(2) - 7, "UART0 RX · 921600", 10, "middle", C["tm"])
wire([(TX0, main.y(2)), (TX0 - 28, main.y(2))], C["v5"])
pinlabel(TX0 + 8, main.y(2), "5V", "start")
flag(TX0 - 28, main.y(2), "5V", C["v5"])

# ---------------- UM982 COM1 (main UART1) + PPS ----------------
UX0, UX1 = 170, 370
box(UX0, main.y(6) - 40, UX1, main.y(9) + 22, "UM982 (COM1 only)", None, C["um"])
for pin, lab, d in [(6, "COM1 RX", "l"), (7, "COM1 TX", "r"), (8, "GND", None), (9, "PPS", "r")]:
    y = main.y(pin)
    col = C["gnd"] if lab == "GND" else C["um"]
    wire([(UX1, y), (main.lx, y)], col)
    pinlabel(UX1 - 8, y, lab, "end")
    if d:
        arrow(430, y, col, d)
text(420, main.y(6) - 7, "UART1 TX", 10, "middle", C["um"])
text(420, main.y(7) - 7, "UART1 RX · 460800", 10, "middle", C["um"])
text(420, main.y(9) - 7, "GPIO in", 10, "middle", C["um"])
wire([(UX0, main.y(8)), (UX0 - 28, main.y(8))], C["v5"])
pinlabel(UX0 + 8, main.y(8), "5V", "start")
flag(UX0 - 28, main.y(8), "5V", C["v5"])
# The same PPS output also goes to the coprocessor (net label).
y9 = main.y(9)
wire([(UX0, y9), (UX0 - 24, y9)], C["um"], 2.2)
pinlabel(UX0 + 8, y9, "PPS", "start")
netlabel(UX0 - 24, y9, "PPS → co GP5", C["um"])

# ---------------- microSD (main SPI1) ----------------
SX0, SX1 = 170, 370
if not FULL:
    SY0 = main.y(16) - 14
    box(SX0, SY0, SX1, main.y(20) + 70, "microSD card", ["3.3 V module, no level shifter", "SPI1 · 25 MHz"], C["sd"])
    y12 = main.y(12)
    wire([(main.lx, y12), (420, y12), (420, SY0 + 46), (SX1, SY0 + 46)], C["sd"], 2.2)
    pinlabel(SX1 - 8, SY0 + 46, "CS", "end")
    arrow(395, SY0 + 46, C["sd"], "l")
    for pin, lab in [(19, "CLK"), (20, "DI (MOSI)")]:
        y = main.y(pin)
        wire([(main.lx, y), (SX1, y)], C["sd"], 2.2)
        pinlabel(SX1 - 8, y, lab, "end")
        arrow(420, y, C["sd"], "l")
    yd = main.y(20) + 30
    wire([(SX1, yd), (SX1 + 20, yd)], C["sd"], 2.2)
    pinlabel(SX1 - 8, yd, "DO (MISO)", "end")
    netlabel(SX1 + 20, yd, "SD DO", C["sd"], side="r")
else:
    # The card moves below the board; the speed input takes rows 16-17.
    SY0 = main.y(20) + 46
    box(SX0, SY0, SX1, SY0 + 140, "microSD card", ["3.3 V module, no level shifter", "SPI1 · 25 MHz"], C["sd"])
    for pin, lane, row, lab in [(19, 425, SY0 + 40, "CLK"), (20, 445, SY0 + 58, "DI (MOSI)")]:
        y = main.y(pin)
        wire([(main.lx, y), (lane, y), (lane, row), (SX1, row)], C["sd"], 2.2)
        pinlabel(SX1 - 8, row, lab, "end")
        arrow(400, row, C["sd"], "l")
    for row, lab, net in [(SY0 + 76, "CS", "SD CS"), (SY0 + 94, "DO (MISO)", "SD DO")]:
        wire([(SX1, row), (SX1 + 20, row)], C["sd"], 2.2)
        pinlabel(SX1 - 8, row, lab, "end")
        netlabel(SX1 + 20, row, net, C["sd"], side="r")
    y12 = main.y(12)
    wire([(main.lx, y12), (main.lx - 30, y12)], C["sd"], 2.2)
    netlabel(main.lx - 30, y12, "SD CS", C["sd"])

    # ---------------- BMP581 and TF-Luna on I2C1 (net labels) ----------------
    for pin, net, d in [(4, "I2C SDA", None), (5, "I2C SCL", "l"), (10, "BMP INT", "r")]:
        y = main.y(pin)
        wire([(main.lx, y), (main.lx - 30, y)], C["bmp"], 2.2)
        netlabel(main.lx - 30, y, net, C["bmp"])
    text(420, main.y(4) - 12, "I2C1 · 400 kHz", 10, "end", C["bmp"])
    BY = SY0 + 170
    box(SX0, BY, SX1, BY + 120, "BMP581 baro", ["I2C addr 0x46 (SDO to GND)"], C["bmp"])
    for i, (lab, net) in enumerate([("SDA", "I2C SDA"), ("SCL", "I2C SCL"), ("INT", "BMP INT")]):
        row = BY + 42 + 18 * i
        wire([(SX1, row), (SX1 + 20, row)], C["bmp"], 2.2)
        pinlabel(SX1 - 8, row, lab, "end")
        netlabel(SX1 + 20, row, net, C["bmp"], side="r")
    for i, (lab, fl, col) in enumerate([("VDD", "3V3", C["v3"]), ("VDDIO", "3V3", C["v3"]), ("GND", "GND", C["gnd"])]):
        row = BY + 42 + 18 * i
        wire([(SX0, row), (SX0 - 28, row)], col)
        pinlabel(SX0 + 8, row, lab, "start")
        flag(SX0 - 28, row, fl, col)
    LY = BY + 150
    box(SX0, LY, SX1, LY + 140, "TF-Luna (rodless pole)", ["I2C addr 0x10, polled, no INT", "pin 5 to GND before power-on: I2C mode"],
        C["lidar"])
    for i, (lab, net) in enumerate([("2 SDA", "I2C SDA"), ("3 SCL", "I2C SCL")]):
        row = LY + 42 + 18 * i
        wire([(SX1, row), (SX1 + 20, row)], C["bmp"], 2.2)
        pinlabel(SX1 - 8, row, lab, "end")
        netlabel(SX1 + 20, row, net, C["bmp"], side="r")
    for i, (lab, fl, col) in enumerate([("1 +5V", "5V", C["v5"]), ("4 GND", "GND", C["gnd"]), ("5 CFG", "GND", C["gnd"])]):
        row = LY + 42 + 18 * i
        wire([(SX0, row), (SX0 - 28, row)], col)
        pinlabel(SX0 + 8, row, lab, "start")
        flag(SX0 - 28, row, fl, col)

    # ---------------- Wheel / ground-speed input (main GP12 / GP13) ----------------
    PY0 = main.y(16) - 44
    box(SX0, PY0, SX1, main.y(17) + 34, "Speed input stage", ["opto-isolated, from 12 V tractor signals"], C["spd"])
    for pin, lab in [(16, "A (Hall, ISO 11786)"), (17, "B (encoder)")]:
        y = main.y(pin)
        wire([(SX1, y), (main.lx, y)], C["spd"], 2.2)
        pinlabel(SX1 - 8, y, lab, "end")
        arrow(430, y, C["spd"], "r")
    text(420, main.y(16) - 7, "GPIO in, pull-up", 10, "middle", C["spd"])
    for row, fl, col in [(main.y(16), "3V3", C["v3"]), (main.y(17), "GND", C["gnd"])]:
        wire([(SX0, row), (SX0 - 28, row)], col)
        pinlabel(SX0 + 8, row, fl, "start")
        flag(SX0 - 28, row, fl, col)
y34 = main.y(34)
wire([(main.rx, y34), (MX1 + 34, y34)], C["sd"], 2.2)
netlabel(MX1 + 34, y34, "SD DO", C["sd"], side="r")
for y, lab, col in [(SY0 + 64, "3V3", C["v3"]), (SY0 + 82, "GND", C["gnd"])]:
    wire([(SX0, y), (SX0 - 28, y)], col)
    pinlabel(SX0 + 8, y, lab, "start")
    flag(SX0 - 28, y, lab, col)

# ---------------- Main power pins ----------------
for pin, lab, col in [(40, "5V", C["v5"]), (38, "GND", C["gnd"]), (36, "3V3", C["v3"])]:
    y = main.y(pin)
    wire([(main.rx, y), (MX1 + 40, y)], col)
    flag(MX1 + 40, y, lab, col, side="r")
text(MX1 + 100, main.y(40) + 4, "VBUS: 5 V from the main Pico's USB → TM210, UM982, "
     + ("TF-Luna, " if FULL else "") + "coprocessor", 11, fill=C["v5"])
text(MX1 + 100, main.y(38) + 4, "GND: one ground for both boards and every module", 11, fill=C["gnd"])
text(MX1 + 100, main.y(36) + 4, "3V3(OUT) of the main Pico → microSD"
     + (", BMP581, speed input stage" if FULL else ""), 11, fill=C["v3"])

# ---------------- The link (main right header ↔ coprocessor left header) ----------------
# (main pin, coprocessor pin, direction "r" = main → co, label at the main end, label at the co end, colour)
# The main unit's pin order is nearly the reverse of the coprocessor's, so the
# wires must cross: each gets its own colour, and a white edge where it crosses.
LINK = [
    (21, 2, "r", "TX (PIO)", "UART0 RX", "#1e3a8a"),
    (22, 1, "l", "RX (PIO)", "UART0 TX", "#0891b2"),
    (24, 5, "l", "CTS in", "UART0 RTS", "#0f766e"),
    (25, 4, "r", "RTS out", "UART0 CTS", "#65a30d"),
    (27, 6, "r", "SYNC out", "SYNC in", "#c2410c"),
    (23, 3, None, "GND", "GND", C["gnd"]),
]
LANES = [744 + i * 26 for i in range(len(LINK))]


def crossings(order):
    segs_h, segs_v = [], []
    for (mp, cp, *_), x in zip(LINK, order):
        ym, yc = main.y(mp), co.y(cp)
        segs_h += [(main.rx, x, ym), (x, co.lx, yc)]
        segs_v.append((x, min(ym, yc), max(ym, yc)))
    n = 0
    for x0, x1, y in segs_h:
        for vx, v0, v1 in segs_v:
            if min(x0, x1) < vx < max(x0, x1) and v0 < y < v1:
                n += 1
    return n


best = min(itertools.permutations(LANES), key=crossings)
for (mp, cp, d, lm, lc, col), x in zip(LINK, best):
    ym, yc = main.y(mp), co.y(cp)
    # white edge first (from the board edges, so the pads stay whole), then the wire
    wire([(MX1, ym), (x, ym), (x, yc), (CX0, yc)], "#ffffff", 7)
    wire([(main.rx, ym), (x, ym), (x, yc), (co.lx, yc)], col, 2.4)
    if d:
        arrow(MX1 + 30, ym, col, d)
        arrow(CX0 - 30, yc, col, d)
for mp, cp, d, lm, lc, col in LINK:
    text(MX1 + 46, main.y(mp) - 6, lm, 9.5, "start", col, "bold",
         'stroke="#ffffff" stroke-width="3" paint-order="stroke"')
    text(CX0 - 46, co.y(cp) - 6, lc, 9.5, "end", col, "bold",
         'stroke="#ffffff" stroke-width="3" paint-order="stroke"')
text((MX1 + CX0) / 2, main.y(27) - 40, "Link: UART 4 MBaud, 8N1, RTS/CTS", 12.5, "middle", C["link"], "bold")
text((MX1 + CX0) / 2, main.y(27) - 24, "short wires (< 20 cm), a ground beside them", 10.5, "middle", C["mute"])


# The receiver's PPS on the coprocessor too (NTP server, a check of the link time fit)
y7 = co.y(7)
wire([(co.lx, y7), (CX0 - 22, y7)], C["um"], 2.2)
netlabel(CX0 - 22, y7, "PPS", C["um"])
text(CX0 - 60, y7 + 4, "PPS in (edge stamp)", 9.5, "end", C["um"], "bold")

# Reset of the coprocessor: main GP20 (pin 26) → co RUN (pin 30), as net labels
y26 = main.y(26)
wire([(main.rx, y26), (MX1 + 26, y26)], C["ctl"], 2.2)
netlabel(MX1 + 26, y26, "CO RUN", C["ctl"], side="r")
y30 = co.y(30)
wire([(co.rx, y30), (CX1 + 30, y30)], C["ctl"], 2.2)
netlabel(CX1 + 30, y30, "CO RUN ← main GP20", C["ctl"], side="r")
text(CX1 + 38, y30 + 24, "10 kΩ from RUN to co 3V3(OUT)", 9.5, fill=C["ctl"], weight="bold")

# ---------------- W5500 on the coprocessor (SPI1, GP10-15) ----------------
# SPI1, so that SPI0's pins GP0-3 stay the link's (an SPI link needs them).
EX0, EX1 = 760, 930
box(EX0, co.y(14) - 44, EX1, co.y(20) + 92, "W5500 Ethernet", ["3.3 V module (about 130 mA)"], C["eth"])
for pin, lab, d in [(14, "SCK", "l"), (15, "MOSI", "l"), (16, "MISO", "r"), (17, "CS", "l"),
                    (19, "RSTn", "l"), (20, "INTn", "r")]:
    y = co.y(pin)
    wire([(co.lx, y), (EX1, y)], C["eth"], 2.2)
    pinlabel(EX1 - 8, y, lab, "end")
    arrow(CX0 - 40, y, C["eth"], d)
text((EX0 + EX1) / 2, co.y(14) - 52, "SPI1 on GP10-15", 10.5, "middle", C["eth"], "bold")
for y, lab, col in [(co.y(20) + 30, "3V3 co", C["v3"]), (co.y(20) + 48, "GND", C["gnd"])]:
    wire([(EX0, y), (EX0 - 26, y)], col)
    pinlabel(EX0 + 8, y, "3V3" if lab.startswith("3V3") else lab, "start")
    flag(EX0 - 26, y, lab, col)

# ---------------- Coprocessor power ----------------
y39 = co.y(39)
xd = CX1 + 70
wire([(co.rx, y39), (xd - 10, y39)], C["v5"])
a(f'<path d="M{xd + 10},{y39 - 9} L{xd + 10},{y39 + 9} L{xd - 8},{y39} Z" fill="{C["v5"]}"/>')
a(f'<line x1="{xd - 10}" y1="{y39 - 9}" x2="{xd - 10}" y2="{y39 + 9}" stroke="{C["v5"]}" stroke-width="3"/>')
wire([(xd + 10, y39), (xd + 40, y39)], C["v5"])
flag(xd + 40, y39, "5V", C["v5"], side="r")
text(xd, y39 - 16, "Schottky", 10, "middle", C["v5"], "bold")
for pin, lab, col in [(38, "GND", C["gnd"]), (36, "3V3 co", C["v3"])]:
    y = co.y(pin)
    wire([(co.rx, y), (CX1 + 40, y)], col)
    flag(CX1 + 40, y, lab, col, side="r")
text(xd + 100, y39 + 4, "VSYS ← main 5 V through a Schottky diode", 11, fill=C["v5"])
text(CX1 + 110, co.y(36) + 4, "3V3(OUT) of the Pico 2 W → W5500 only", 11, fill=C["v3"])

for x, y, t, anc in NUMS:
    text(x, y, t, 10.5, anc, C["mute"], "bold", 'stroke="#ffffff" stroke-width="4" paint-order="stroke"')

# ---------------- Notes ----------------
NY = co.y(20) + 130
if FULL:
    NY = max(NY, LY + 180)
notes = [
    "TX goes to RX on every UART: main GP16 → co GP1, co GP0 → main GP17; and RTS goes to CTS: main GP19 → co GP2, co GP3 → main GP18.",
    "Power: only the main Pico's USB powers the unit. Its VBUS (5 V) feeds the TM210, the UM982 and, through a Schottky diode "
    "(for example 1N5819), the Pico 2 W's VSYS.",
    "The diode keeps the Pico 2 W's own USB (for flashing or its log) from feeding the main unit. Don't join the two boards' VBUS or 3V3 pins.",
    "Each 3V3(OUT) feeds only its own modules: the main Pico's the microSD, the Pico 2 W's the W5500 (about 130 mA, peaks higher).",
    "Grounds: every module and both boards share one ground; the link carries its own ground wire (main pin 23 to co pin 3).",
    "UM982: only COM1 goes to the Pico, PPS to GP6. Check that its COM1 TX and PPS swing 3.3 V, not 5 V, before wiring them.",
    "Main GP20 resets the Pico 2 W through its RUN pin: it only pulls low or lets go, never drives high. Fit 10 kΩ from RUN "
    "to the Pico 2 W's 3V3(OUT).",
    "BMP581 and wheel speed keep the main unit's pins of docs/wiring.svg (GP2/3/7, GP12/13); they are left out here. "
    "The front camera unit (optical flow) is on the network only, no wires.",
    "The W5500 is on the Pico 2 W's SPI1 (GP10 SCK, GP11 MOSI, GP12 MISO, GP13 CS, GP14 RSTn, GP15 INTn), "
    "so the link's pins GP0-3 (SPI0) stay free for an SPI link.",
    "UM982 PPS goes to both boards (main GP6, co GP5): one output into two inputs, short wires, no other load on it.",
]
if FULL:
    notes[7] = ("I2C1 (GP2/GP3) carries the BMP581 and the TF-Luna at 400 kHz: one set of pull-ups on the bus (the BMP581 breakout's), "
                "short wires to the TF-Luna.")
    notes += [
        "TF-Luna: 5 V supply, 3.3 V logic; its pin 5 to GND before power-on selects I2C. Only on the rodless survey pole.",
        "Speed input: never wire a 12 V tractor signal straight to GP12/GP13; one Hall pickup or ISO 11786 signal on A, "
        "a quadrature encoder on A and B. Only on the tractor.",
        "Front camera unit (optical flow): over the network only (UDP on Wi-Fi or Ethernet), no trigger, strobe or serial wire.",
    ]
    notes[3] = ("Each 3V3(OUT) feeds only its own modules: the main Pico's the microSD, the BMP581 and the speed input stage, "
                "the Pico 2 W's the W5500 (about 130 mA, peaks higher).")
NH = 64 + 19 * len(notes)
H = NY + NH + 30
a(f'<rect x="-20" y="{NY}" width="{W - 60}" height="{NH}" rx="8" fill="#fffbeb" stroke="#fcd34d"/>')
text(-2, NY + 24, "Before you power it up", 13.5, weight="bold")
for i, n in enumerate(notes):
    text(-2, NY + 48 + i * 19, "• " + n, 11.5)

a("</g></svg>")
head = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
        f'font-family="Segoe UI, Helvetica, Arial, sans-serif">',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>']
open(OUT, "w", encoding="utf-8").write("\n".join(head + out) + "\n")
