#!/usr/bin/env python3
"""Worst joint forces of a planar double pendulum, for stress checks.

Sweeps both link angles and all corners of speed and torque, solves the motion
and returns the largest force that each joint must carry. SI units. Angles are
absolute and zero when hanging. Needs numpy.

  python3 joint_loads.py --m1 0.298 --l1 0.044 --I1 6e-4 --L1 0.14 \
      --m2 0.137 --l2 0.008 --I2 1.3e-4 --w1 16 --w2 16 --t1 0.41 --t2 0.41 --motor2 base

--motor2 base: motor 2 stands on the base and acts on the absolute angle of
link 2. link: it is carried by link 1 and reacts on it. free: no elbow motor.
--J1add and --J2add add rotor inertia seen at each joint, on absolute angles,
which is right for motors on the base. --tip adds a pull at the end of link 2,
N, along x or z in either direction; it needs --L2.
"""
import argparse
import itertools

import numpy as np

G = 9.81


def loads(p, q1, q2, w1, w2, t1, t2, tip=(0.0, 0.0)):
    """Forces (x, z) on link 1 at the shoulder and on link 2 at the elbow, and accelerations."""
    s1, c1, s2, c2 = np.sin(q1), np.cos(q1), np.sin(q2), np.cos(q2)
    h = p.m2 * p.L1 * p.l2
    c, s = np.cos(q1 - q2), np.sin(q1 - q2)
    m11 = p.I1 + p.m1 * p.l1**2 + p.m2 * p.L1**2 + p.J1add
    m22 = p.I2 + p.m2 * p.l2**2 + p.J2add
    m12 = h * c
    r1 = t1 - (t2 if p.motor2 == "link" else 0.0)
    b1 = r1 - h * s * w2**2 - (p.m1 * p.l1 + p.m2 * p.L1) * G * s1
    b2 = t2 + h * s * w1**2 - p.m2 * p.l2 * G * s2
    # A pull at the tip, turned into joint torques; z points up.
    b1 = b1 + p.L1 * (c1 * tip[0] + s1 * tip[1])
    b2 = b2 + p.L2 * (c2 * tip[0] + s2 * tip[1])
    det = m11 * m22 - m12**2
    a1 = (m22 * b1 - m12 * b2) / det
    a2 = (m11 * b2 - m12 * b1) / det

    def acc(length, sn, cs, w, a):
        return length * (cs * a - sn * w**2), length * (sn * a + cs * w**2)

    ax1, az1 = acc(p.l1, s1, c1, w1, a1)
    axe, aze = acc(p.L1, s1, c1, w1, a1)
    axr, azr = acc(p.l2, s2, c2, w2, a2)
    fex = p.m2 * (axe + axr) - tip[0]
    fez = p.m2 * (aze + azr + G) - tip[1]
    return (p.m1 * ax1 + fex, p.m1 * (az1 + G) + fez), (fex, fez), (a1, a2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("m1", "l1", "I1", "L1", "m2", "l2", "I2", "w1", "w2", "t1"):
        ap.add_argument("--" + name, type=float, required=True)
    for name in ("t2", "J1add", "J2add", "L2", "tip"):
        ap.add_argument("--" + name, type=float, default=0.0)
    ap.add_argument("--motor2", choices=("base", "link", "free"), required=True)
    p = ap.parse_args()
    if p.tip and not p.L2:
        ap.error("--tip needs --L2")
    if p.motor2 == "free" and p.t2:
        ap.error("--motor2 free takes no --t2")
    grid = np.radians(np.arange(0, 360, 3))
    q1, q2 = np.meshgrid(grid, grid, indexing="ij")
    best = {}
    pulls = [(0.0, 0.0)] if not p.tip else [(p.tip, 0), (-p.tip, 0), (0, p.tip), (0, -p.tip)]
    # Forces are linear in w^2 and torque, so the largest one is at a corner of the ranges.
    for k1, k2, u1, u2 in itertools.product((0, 1), (0, 1), (-1, 1), (-1, 1)):
        for tip in pulls:
            case = (k1 * p.w1, k2 * p.w2, u1 * p.t1, u2 * p.t2)
            sh, el, (a1, a2) = loads(p, q1, q2, *case, tip)
            for name, value in (("shoulder force N", np.hypot(*sh)), ("elbow force N", np.hypot(*el)),
                                ("link 1 acceleration rad/s2", abs(a1)), ("link 2 acceleration rad/s2", abs(a2))):
                i = np.unravel_index(np.argmax(value), value.shape)
                if name not in best or value[i] > best[name][0]:
                    best[name] = (value[i], np.degrees(q1[i]), np.degrees(q2[i]), *case, tip)
    print(f"{'result':28}{'worst':>9}   q1, q2 deg; w1, w2 rad/s; t1, t2 N m; tip pull N")
    for name, (v, a, b, *rest) in best.items():
        w1, w2, t1, t2, tip = rest
        print(f"{name:28}{v:9.2f}   {a:.0f}, {b:.0f}; {w1:g}, {w2:g}; {t1:g}, {t2:g}; {tip[0]:g}, {tip[1]:g}")


if __name__ == "__main__":
    main()
