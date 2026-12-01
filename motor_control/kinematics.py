"""Arm kinematics, ported from arm_pick_place_sim.m (Craig modified DH).

Angles here are SERVO degrees: 0 on every joint = all links vertical.
DH theta = servo angle + (0, 90, 0, 0). Lengths are in mm, table is z = 0.
"""
import math

OFFSET = (0.0, 90.0, 0.0, 0.0)


class Unreachable(ValueError):
    pass


def forward(servo_deg, g):
    """Return (joint3, joint4, tip) positions as (x, y, z) tuples."""
    t1, t2, t3, t4 = (math.radians(s + o) for s, o in zip(servo_deg, OFFSET))
    c1, s1, t23 = math.cos(t1), math.sin(t1), t2 + t3
    r3 = g["a1"] + g["a2"] * math.cos(t2)
    z3 = g["d1"] + g["a2"] * math.sin(t2)
    r4 = r3 + g["a3"] * math.cos(t23)
    z4 = z3 + g["a3"] * math.sin(t23)
    reach = g["G"] * math.cos(t4)
    side = -g["G"] * math.sin(t4)
    rt, zt = r4 + reach * math.cos(t23), z4 + reach * math.sin(t23)
    return ((r3 * c1, r3 * s1, z3),
            (r4 * c1, r4 * s1, z4),
            (rt * c1 - side * s1, rt * s1 + side * c1, zt))


def inverse(p, wrist_deg, g, previous, limits):
    """Servo angles that put the tip at p, inside limits, closest to previous.

    limits is a list of four (min_deg, max_deg) pairs.
    """
    x, y, z = p
    t4 = math.radians(wrist_deg)
    link = g["a3"] + g["G"] * math.cos(t4)
    side = -g["G"] * math.sin(t4)
    rho2 = x * x + y * y
    found = []
    if rho2 >= side * side:
        for b1 in (1, -1):
            t1 = math.atan2(y, x) - math.atan2(side, b1 * math.sqrt(rho2 - side * side))
            u = math.cos(t1) * x + math.sin(t1) * y - g["a1"]
            v = z - g["d1"]
            c3 = (u * u + v * v - g["a2"] ** 2 - link ** 2) / (2 * g["a2"] * link)
            if abs(c3) > 1:
                continue
            for b3 in (1, -1):
                t3 = math.atan2(b3 * math.sqrt(1 - c3 * c3), c3)
                t2 = math.atan2(v, u) - math.atan2(link * math.sin(t3),
                                                   g["a2"] + link * math.cos(t3))
                servo = [(math.degrees(t) - o + 180) % 360 - 180
                         for t, o in zip((t1, t2, t3, t4), OFFSET)]
                if all(lo - 1e-6 <= s <= hi + 1e-6 for s, (lo, hi) in zip(servo, limits)):
                    found.append(servo)
    if not found:
        raise Unreachable("Tip position (%.1f, %.1f, %.1f) mm with wrist %.1f deg is out of "
                          "reach within the joint limits." % (x, y, z, wrist_deg))
    return min(found, key=lambda s: sum((a - b) ** 2 for a, b in zip(s, previous)))
