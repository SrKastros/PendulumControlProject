"""Interference of every pair of bodies with both links hanging. Usage: python check_static.py share shares [ids...]"""
import sys

import assembly as A
import collide as C

# Drawn overlapping on purpose, up to this volume in mm3: the ribs of cap and pulley hold the magnet, the feet of the clip press on the board,
# the pins of the Pi stand in the contacts of the header, and those of the header in the CAN board.
PRESSED = {("P12", "B04"): 0.3, ("P04", "B04"): 0.3, ("B05", "P13"): 6, ("E13", "E04"): 35, ("E03", "E13"): 100}

share, shares, only = int(sys.argv[1]), int(sys.argv[2]), set(sys.argv[3:])
items = A.build_all()
S = [(i.id, i.shape, C.bb(i.shape)) for i in items]
name = {i.id: i.name for i in items}
where = {f"F{k + 1:03d}": f["where"] for k, f in enumerate(A.FASTENERS)}
invalid = [i.id for i in items if not i.shape.is_valid] if share == 0 else []
if share == 0:
    print(len(items), "bodies, invalid:", invalid)
hits, n, m = [], 0, 0
for a in range(len(S)):
    for b in range(a + 1, len(S)):
        if only and not only & {S[a][0], S[b][0]}:
            continue
        if C.boxes_touch(S[a][2], S[b][2]):
            m += 1
            if m % shares == share:
                n += 1
                v = C.common(S[a][1], S[b][1])
                if isinstance(v, str) or v > PRESSED.get((S[a][0][:3], S[b][0][:3]), 0.05):
                    hits.append((S[a][0], S[b][0], v if isinstance(v, str) else round(v, 2)))
print("share", share, "pairs measured", n)
for a, b, v in hits:
    print("HIT", a, b, v, "|", name[a], where.get(a, ""), "|", name[b], where.get(b, ""))
sys.exit(bool(hits or invalid))
