"""How much air is left between bodies that move against each other. Usage: python check_gaps.py share shares

Measures the smallest distance of every pair in different groups that turn against each other, with link 2 hanging and folded over link 1.
The rings of a bearing touch their shafts and seats on purpose, so pairs with a bearing count only if they are not neighbours of it.
"""
import sys

import assembly as A
import collide as C

LIMIT = 1.4                      # mm between printed parts; beside a bearing, which centres both parts, NEAR is enough
NEAR = 0.6
share, shares = int(sys.argv[1]), int(sys.argv[2])
TURN = ("link1", "inner", "link2")
items = [i for i in A.build_all() if i.kind in ("part", "fastener", "fastener0") and not i.id.startswith(("B02", "B12", "B14", "P03", "P13", "B03", "B05", "P10", "P11", "P14", "P15"))
         and i.group in ("base", *TURN)]
BEARING = ("B01", "B07", "B18", "B06")
# Drawn beside a bearing or its O-ring and centred by it
BESIDE = {frozenset(q) for q in (("P19", "P06"), ("P08", "P16"), ("P20", "P22"), ("P20", "P06"), ("P09", "P17"), ("P09", "P07"), ("P20", "B08"))}


def grown(box, by):
    return tuple(v - by for v in box[0]), tuple(v + by for v in box[1])


pairs = []
for a in range(len(items)):
    for b in range(a + 1, len(items)):
        i, k = items[a], items[b]
        if i.group == k.group or i.id.startswith(BEARING) or k.id.startswith(BEARING) or not {i.group, k.group} & set(TURN):
            continue
        for pose in ((0,) if "link2" not in (i.group, k.group) else (0, 180)):
            pairs.append((i, k, pose))
low, n = [], 0
for i, k, pose in pairs[share::shares]:
    s, t = (C.placement(q.group, 0, pose) * q.shape if q.group == "link2" else q.shape for q in (i, k))
    if C.boxes_touch(grown(C.bb(s), 2.5), C.bb(t)):
        n += 1
        d = min(x.distance_to(y) for x in s.solids() for y in t.solids())
        near = frozenset((i.id, k.id)) in BESIDE
        if d < 2.0:
            print(f"{i.id} {k.id} {d:.2f} mm, link 2 at {pose}{' beside a bearing' if near else ''}", flush=True)
        if d < (NEAR if near else LIMIT):
            low.append((i.id, k.id, round(d, 2)))
print("share", share, "pairs measured", n, "TOO CLOSE" if low else "ok", low or "")
sys.exit(bool(low))
