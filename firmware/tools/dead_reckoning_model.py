#!/usr/bin/env python3
"""Error model for dead reckoning through a GNSS outage (plans/dead-reckoning.md).

Horizontal position error, 1 sigma, from the moment GNSS is lost, on a straight
run at constant speed. Short-time closed forms (outage << Schuler period); every
term is independent and added as a root sum of squares. All inputs are estimates:
change them here and rerun to regenerate the tables in the plan.

    python firmware/tools/dead_reckoning_model.py
"""
import math

G = 9.80665
DEG = math.pi / 180

# name: (gyro ARW x/y, z [deg/sqrt h], gyro bias instability x/y, z [deg/h],
#        accel noise [ug/sqrt Hz], accel bias instability [mg])
IMUS = {
    "TM210 (bench Allan runs)": (1.25, 0.48, 1.7, 1.7, 143, 0.04),
    "1 × ISM330DHCX": (0.21, 0.21, 3.0, 3.0, 60, 0.05),
    "3 × ISM330DHCX averaged": (0.21 / math.sqrt(3), 0.21 / math.sqrt(3),
                                3.0 / math.sqrt(3), 3.0 / math.sqrt(3),
                                60 / math.sqrt(3), 0.05 / math.sqrt(3)),
    "SCH16T-K01": (0.015, 0.025, 0.3, 0.3, 82, 0.015),
}

V = 3.0                 # m/s, about 11 km/h
DV0 = 0.02              # m/s, velocity error of the converged GNSS/INS at loss
PSI0 = 0.1 * DEG        # heading error at loss (single antenna, course heading)
SIDE_SLIP = 0.02        # m/s, real sideways velocity the NHC holds at zero
FLOW_SCALE = 0.01       # flow scale error after learning against RTK
FLOW_YAW = 0.2 * DEG    # camera yaw (mounting) error
FLOW_NOISE = 0.02       # m/s per flow sample
FLOW_DT = 0.1           # s, 10 Hz flow window
WHEEL_SCALE = 0.02      # wheel scale error while holding the learned value

T = [1, 2, 5, 10, 20, 30, 60]


def unpack(p):
    nxy, nz, bxy, bz, an, ab = p
    return (nxy * DEG / 60, nz * DEG / 60, bxy * DEG / 3600, bz * DEG / 3600,
            an * 1e-6 * G, ab * 1e-3 * G)


def rss(*a):
    return math.sqrt(sum(x * x for x in a))


def free_axis(p, t):
    """One horizontal axis, unaided: accel bias, VRW, tilt from gyro bias and ARW."""
    nxy, _, bxy, _, an, ab = unpack(p)
    return rss(0.5 * ab * t * t, an * math.sqrt(t ** 3 / 3),
               G * bxy * t ** 3 / 6, G * nxy * math.sqrt(t ** 5 / 20))


def heading_cross2(p, t, initial=True):
    """Squared cross-track error from heading: z gyro bias and ARW, plus the error at loss."""
    _, nz, _, bz, _, _ = unpack(p)
    h = (V * bz * t * t / 2) ** 2 + (V * nz * math.sqrt(t ** 3 / 3)) ** 2
    if initial:
        h += (V * PSI0 * t) ** 2
    return h


def free(p, t):
    return math.sqrt(2 * (free_axis(p, t) ** 2 + (DV0 * t) ** 2)
                     + heading_cross2(p, t, initial=False))


def nhc(p, t):
    along = rss(free_axis(p, t), DV0 * t)
    return math.sqrt(along ** 2 + heading_cross2(p, t) + (SIDE_SLIP * t) ** 2)


def _flow_like(p, t, scale):
    rw = FLOW_NOISE * math.sqrt(FLOW_DT * t)
    along = rss(scale * V * t, rw)
    cross2 = heading_cross2(p, t) + (FLOW_YAW * V * t) ** 2 + rw ** 2
    return math.sqrt(along ** 2 + cross2)


def flow(p, t):
    return _flow_like(p, t, FLOW_SCALE)


def wheel(p, t):
    along = WHEEL_SCALE * V * t
    return math.sqrt(along ** 2 + heading_cross2(p, t) + (SIDE_SLIP * t) ** 2)


def flow_wheel(p, t):
    scale = 1 / math.sqrt(1 / FLOW_SCALE ** 2 + 1 / WHEEL_SCALE ** 2)
    return _flow_like(p, t, scale)


def fmt(x):
    if x < 0.095:
        return f"{x * 100:.1f} cm"
    if x < 0.995:
        return f"{x * 100:.0f} cm"
    return f"{x:.1f} m" if x < 9.95 else f"{x:.0f} m"


CASES = [
    ("Free-inertial", free),
    ("NHC", nhc),
    ("Optical flow", flow),
    ("Wheel pulses + NHC", wheel),
    ("Optical flow + wheel pulses", flow_wheel),
]

if __name__ == "__main__":
    for title, f in CASES:
        print(f"### {title}\n")
        print("| IMU | " + " | ".join(f"{t} s" for t in T) + " |")
        print("|---|" + "---|" * len(T))
        for name, p in IMUS.items():
            print(f"| {name} | " + " | ".join(fmt(f(p, t)) for t in T) + " |")
        print()
