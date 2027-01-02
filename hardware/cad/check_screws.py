"""Checks every screw against the solids it passes through: what it clamps, how much of it reaches the insert, nut or
thread, whether the tip runs into something, and which bodies stand in the way of the key.

For each screw the script shoots lines along its axis: four just outside the thread (material here = wall of a hole),
four just inside it and one on the axis (material here = the screw would run into it). Inserts and T-nuts are not drawn,
so for them the length past the clamped parts is what counts. Bodies in the way of the key only matter if they are
already mounted at that step of docs/build.md, which check_assembly.py looks at. "P02@7" is the rear cover, 7 mm behind
the head.

    python check_screws.py          writes ../analysis/results/screws.csv
"""
import csv
import math
from collections import defaultdict
from pathlib import Path

from build123d import Vector
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.TopAbs import TopAbs_IN

import assembly as A

OUT = Path(__file__).resolve().parent.parent / "analysis" / "results" / "screws.csv"
KEY = {2: 1.3, 2.5: 1.5, 3: 2.0, 4: 2.5, 5: 3.0}      # radius of the key or driver, about


def parts_near(items, box):
    r = []
    for i, b in items:
        if all(getattr(b.min, a) <= getattr(box.max, a) + .5 and getattr(b.max, a) >= getattr(box.min, a) - .5 for a in "XYZ"):
            r.append(i)
    return r


_c = {}


def intervals(it, o, z, L):
    """Lengths along the line o + t z, 0 < t < L, that lie inside the part."""
    if it.id not in _c:
        _c[it.id] = []
        for s in it.shape.solids():
            q = IntCurvesFace_ShapeIntersector()
            q.Load(s.wrapped, 1e-6)
            _c[it.id].append((q, BRepClass3d_SolidClassifier(s.wrapped)))
    r = []
    for q, c in _c[it.id]:
        q.Perform(gp_Lin(gp_Pnt(*o), gp_Dir(*z)), 0.0, L)
        t = sorted([0.0, L] + [q.WParameter(k) for k in range(1, q.NbPnt() + 1)])
        for u, v in zip(t, t[1:]):
            if v - u < 1e-3:
                continue
            c.Perform(gp_Pnt(*(o + z * ((u + v) / 2))), 1e-6)
            if c.State() == TopAbs_IN:
                r.append((u, v))
    return r


def around(o, z, r, n=4):
    u = z.cross(Vector(0, 0, 1) if abs(z.Z) < 0.9 else Vector(1, 0, 0)).normalized()
    v = z.cross(u)
    return [o + (u * math.cos(w) + v * math.sin(w)) * r for w in (0.4 + 2 * math.pi * k / n for k in range(n))]


def inside(it, starts, z, length):
    """Second-largest length inside the part over the lines, so one line that runs along a slot does not decide."""
    n = sorted(sum(max(0.0, min(b, length) - a) for a, b in intervals(it, o, z, length + 1.0)) for o in starts)
    return (n[1] + n[2]) / 2


def main():
    A.build_all()
    solid = [(i, i.shape.bounding_box()) for i in A.ITEMS if i.kind not in ("fastener", "wire")]
    screws = [i for i in A.ITEMS if i.kind == "fastener"]
    rows = []
    for i, f in zip(screws, A.FASTENERS, strict=True):
        o, z = Vector(*f["origin"]), Vector(*f["dir"]).normalized()
        d, length = float(f["size"][1:]), f["length"]
        clamp, thread, jam = {}, {}, {}
        for it in parts_near(solid, i.shape.bounding_box()):
            wall = inside(it, around(o, z, d / 2 + 0.45), z, length)
            bite = inside(it, around(o, z, d / 2 - 0.1), z, length)
            core = sum(max(0.0, min(b, length) - a) for a, b in intervals(it, o, z, length + 1.0) if a < length)
            if wall - bite > 0.25:
                clamp[it.id] = round(wall - bite, 1)
            if bite > 0.25:
                thread[it.id] = round(bite, 1)
            if core > 0.15:
                jam[it.id] = round(core, 1)
        w = f["washer"] if isinstance(f["washer"], float) else A.WASHER[d][1] if f["washer"] else 0
        back = o - z * (A.HEAD["cap"][d][1] + 0.5 if f["head"] != "csk" else 0.2)
        lines = around(back, z * -1, KEY[d])
        box = (A.Location(A.Plane(origin=back, z_dir=z * -1)) * A.Pos(0, 0, 30) * A.Cylinder(KEY[d], 60)).bounding_box()
        way = {it.id: min(h[0][0] for h in hits) for it in parts_near(solid, box)
               if (hits := [h for q in lines if (h := intervals(it, q, z * -1, 60.0))])}
        text = lambda q: " + ".join(f"{k} {v}" for k, v in q.items())
        rows.append(dict(id=i.id, size=f["size"], length=length, head=f["head"], where=f["where"], into=f["into"],
                         clamped=text(clamp), cuts_thread_in=text(thread),
                         past_the_clamped_parts=round(length - sum(clamp.values()) - w, 1), runs_into=text(jam),
                         in_the_way_of_the_key=" ".join(f"{k}@{v:.0f}" for k, v in way.items())))
    with open(OUT, "w", newline="") as h:
        c = csv.DictWriter(h, rows[0].keys())
        c.writeheader()
        c.writerows(rows)
    seen = defaultdict(int)
    for r in rows:
        seen[tuple(v for k, v in r.items() if k != "id")] += 1
    for k, n in sorted(seen.items(), key=str):
        print(n, *k, sep=" | ")
    print(len(rows), "screws")
    blocked = [r["id"] for r in rows if r["runs_into"]]
    if blocked:
        raise SystemExit(f"Screw axes obstructed: {', '.join(blocked)}")


if __name__ == "__main__":
    main()
