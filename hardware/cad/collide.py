"""Exact interference between bodies. Bounding boxes choose the pairs; the common volume of two solids is the verdict."""
import math

from build123d import Pos, Rot

import params as p
from parts import motor_loc


def placement(group, q1=0.0, a2=0.0):
    """Where a group goes at joint angles q1 and a2 (both from hanging, degrees)."""
    if group == "link1":
        return Rot(q1, 0, 0)
    if group == "inner":
        return Rot(a2, 0, 0)
    if group == "link2":
        a = math.radians(q1)
        return Pos(0, p.L1 * math.sin(a), -p.L1 * math.cos(a)) * Rot(a2, 0, 0) * Pos(0, 0, p.L1)
    if group in ("rotor1", "rotor2"):
        i = int(group[-1])
        a = (q1 if i == 1 else a2) * p.RATIO
        T = motor_loc(i)
        return T * Rot(-a, 0, 0) * T.inverse()        # the motor's own x points backwards
    return Pos(0, 0, 0)


def bb(s):
    b = s.bounding_box()
    return tuple(b.min), tuple(b.max)


def boxes_touch(a, b, tol=1e-3):
    return all(a[0][i] < b[1][i] - tol and b[0][i] < a[1][i] - tol for i in range(3))


def common(a, b):
    """Common volume in mm3, solid by solid. A failed boolean is reported, never treated as a pass."""
    v = 0.0
    try:
        for s in a.solids():
            for t in b.solids():
                if boxes_touch(bb(s), bb(t)):
                    c = s & t
                    v += 0.0 if c is None else sum(q.volume for q in c.solids())
    except Exception as e:
        return f"FAILED {type(e).__name__}"
    return v


def against(moving, fixed, vol_tol=0.05):
    """moving, fixed: lists of (id, shape, box). Returns the pairs that share volume and how many pairs were measured."""
    hits, n = [], 0
    for ia, a, ba in moving:
        for ib, b, bb_ in fixed:
            if ia != ib and boxes_touch(ba, bb_):
                n += 1
                v = common(a, b)
                if isinstance(v, str) or v > vol_tol:
                    hits.append((ia, ib, v if isinstance(v, str) else round(v, 2)))
    return hits, n
