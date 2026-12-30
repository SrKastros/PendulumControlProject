"""Both joints turn without end, so every test covers a full turn. Usage: python check_motion.py share shares

1. Link 1 with link 2 straight, against every fixed body: every 10 degrees of a full turn.
2. Link 2 against link 1: every 15 degrees of a full elbow turn; inner shaft against quill and tower: every 15 degrees.
3. The rotors against the fixed bodies: every 15 degrees of a turn.
4. The volume swept by link 2 at every q1 and a2 together, against every fixed body.
5. No cable may be fixed to a body that turns.
"""
import json
import sys

import assembly as A
import collide as C
import params as p
from build123d import Rot
from parts import cx, motor_loc

share, shares = int(sys.argv[1]), int(sys.argv[2])
items = A.build_all()
S = {i.id: i for i in items}


def G(*g):
    return [i for i in items if i.group in g]


def fixed(*g):
    return [(i.id, i.shape, C.bb(i.shape)) for i in G(*g)]


def moved(place, ids):
    out = []
    for i in ids:
        s = place * i.shape
        out.append((i.id, s, C.bb(s)))
    return out


base = fixed("base")
jobs = [("arm", q) for q in range(0, 360, 10)] + [("elbow", q) for q in range(0, 360, 15)] + [("shaft", q) for q in range(15, 360, 15)]
jobs += [("rotor", q) for q in range(15, 360, 15)] + [("swept", 0), ("cables", 0)]
hits, pairs = {}, 0
for kind, q in jobs[share::shares]:
    h, m = [], 0
    if kind == "arm":
        h, m = C.against(moved(Rot(q, 0, 0), G("link1")) + moved(C.placement("link2", q, q), G("link2")), base)
    elif kind == "elbow":
        h, m = C.against(moved(C.placement("link2", 0, q), G("link2")), fixed("link1", "inner"))
    elif kind == "shaft":
        h, m = C.against(moved(Rot(q, 0, 0), G("inner")), base + fixed("link1"))
    elif kind == "rotor":
        for n in (1, 2):
            T = motor_loc(n)
            a, b = C.against(moved(T * Rot(q, 0, 0) * T.inverse(), G(f"rotor{n}")), [x for x in base if not x[0].startswith("B02")])
            h, m = h + a, m + b
    elif kind == "swept":
        arm = [C.bb(i.shape) for i in G("link2")]
        r = max(-b[0][2] for b in arm)
        x0, x1 = min(b[0][0] for b in arm if b[0][2] < -p.L1 - 20), max(b[1][0] for b in arm)
        env = cx(2 * r, x0, x1)
        h, m = C.against([("volume swept by link 2", env, C.bb(env))], base)
        print("swept radius", round(r, 1), "x", round(x0, 1), round(x1, 1))
        r1 = max(-C.bb(i.shape)[0][2] for i in G("link1"))
        env = cx(2 * r1, min(C.bb(S[k].shape)[0][0] for k in ("P07", "B12")), x1)
        a, b = C.against([("volume swept by link 1", env, C.bb(env))], base)
        h, m = h + a, m + b
    else:
        h = [(i.id, "fixed to", i.group) for i in items if i.kind == "wire" and i.group != "base"]
    pairs += m
    for x in h:
        hits.setdefault(f"{x[0]} / {x[1]}", []).append((kind, q, x[2]))
print("share", share, "poses", len(jobs[share::shares]), "pairs measured", pairs)
print(json.dumps(hits, indent=1)[:6000])
sys.exit(bool(hits))
