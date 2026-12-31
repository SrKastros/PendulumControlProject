"""Can the parts be put together, in the order of docs/build.md? Writes ../analysis/results/assembly_path.json

1. Moves each group along its way in and looks for collisions.
2. For every screw, looks whether a part that is already there stands in the way of its key. Reads
   ../analysis/results/screws.csv, so run check_screws.py first.
"""
import csv
import json
import sys
from pathlib import Path

from build123d import Pos

import assembly as A
import collide as C

OUT = Path(__file__).resolve().parent.parent / "analysis" / "results" / "assembly_path.json"
S = {i.id: i for i in A.build_all()}
WAY = [2, 5, 10, 20, 35, 55, 80, 120]


def motor(i):
    return [f"P03.{i}", f"B03.{i}s", f"B03.{i}r", f"P04.{i}", f"P12.{i}", f"B04.{i}", f"B05.{i}", f"P13.{i}"]


FASTENERS = {f["where"]: [] for f in A.FASTENERS}
for item, f in zip([i for i in A.ITEMS if i.kind == "fastener"], A.FASTENERS, strict=True):
    FASTENERS[f["where"]].append(item.id)

IDLER = ["B14", "B15.1", "B15.2", "B16", "N02", *FASTENERS["idler of the elbow belt"]]
ENCODER = {i: [f"P03.{i}", f"B03.{i}s", f"B03.{i}r", f"P04.{i}", f"P12.{i}", f"B04.{i}"] for i in (1, 2)}
HOLLOW = ["P05"]
BENCH1 = ["P18", "B18.2"]
BENCH2 = ["P19", "B07.1", "P20", *FASTENERS["bearing keeper to rear bench"]]
STOP1 = ["P21", "B06.4", *FASTENERS["stop ring to hollow shaft"]]
STOP2 = ["P22", "B06.2", "B08", "N01"]
SCREWS1, SCREWS2 = FASTENERS["central bench to tower"], FASTENERS["rear bench to tower"]
LID = ["P08", "B07.2"]
CASE = ["P07", "N03", "B06.1", *IDLER]
WHEEL = ["P09", "B01.1", "B01.2"]
CAP = ["P17", "B06.3", *FASTENERS["through the elbow post"]]
BOLT = FASTENERS["through the inner shaft"]

STEPS = [  # name, what moves, direction it comes from, what is already there
    ("hollow shaft into the tower, from behind", HOLLOW, (-1, 0, 0), ["P01", "B18.1"]),
    ("encoder board into the cradle, from behind", ["B05.1", "P13.1"], (-1, 0, 0), ENCODER[1]),
    ("motor 1 into the tower, from behind", motor(1), (-1, 0, 0), ["P01", "B18.1", *HOLLOW]),
    ("central bench over the hollow shaft, from behind", [*BENCH1, *SCREWS1], (-1, 0, 0), ["P01", *HOLLOW, "B02.1", *motor(1)]),
    ("stop ring of the hollow shaft, from behind", STOP1, (-1, 0, 0), ["P01", *HOLLOW, *BENCH1, *SCREWS1, *motor(1)]),
    ("inner shaft with its pulley, from behind", ["P06"], (-1, 0, 0), ["P01", *HOLLOW, *BENCH1, *SCREWS1, *STOP1, "B02.1", *motor(1)]),
    ("motor 2 into the tower, from behind", motor(2), (-1, 0, 0), ["P01", "P05", "P06", *BENCH1, *SCREWS1, "B02.1", *motor(1)]),
    ("rear bench over the inner shaft, from behind", [*BENCH2, *SCREWS2], (-1, 0, 0), ["P01", "P06", *BENCH1, "B02.1", "B02.2", *motor(1), *motor(2)]),
    ("stop cap, washer and lock nut of the inner shaft, from behind", STOP2, (-1, 0, 0), ["P01", "P06", *BENCH2, *SCREWS2, *motor(2)]),
    ("case of link 1 with the O-ring, from the front", CASE, (1, 0, 0), ["P01", *HOLLOW, "B18.1", "P06"]),
    ("link 2 and the front pulley with the belt, from the front", [*WHEEL, "P16", "B12"], (1, 0, 0),
     ["P01", *CASE, *HOLLOW, "P06", *FASTENERS["link 1 to its hollow shaft"]]),
    ("hub cap with its O-ring and screw, from the front", CAP, (1, 0, 0), [*CASE, *WHEEL]),
    ("screw through the inner shaft, from the front", BOLT, (1, 0, 0), [*CASE, *WHEEL, "P16", "P06", *LID]),
    ("lid with its bearing, from the front, with link 2 hanging", LID, (1, 0, 0), [*CASE, *WHEEL, *CAP, *BOLT, "P16", "B12"]),
    ("motor 2 out again without its belt, benches in place", motor(2), (-1, 0, 0), ["P01", *BENCH1, *SCREWS1, *BENCH2, *SCREWS2, *STOP2, "P06"]),
    ("motor 1 out again without its belt, benches in place", motor(1), (-1, 0, 0), ["P01", *BENCH1, *SCREWS1, *BENCH2, *SCREWS2, *motor(2)]),
    ("crosspiece onto both rails, from below", ["P23"], (0, 0, -1), ["P11", "G01.1", "G01.2", *FASTENERS["floor to rail"]]),
    ("tower onto the base", ["P01"], (0, 0, 1), ["P10"]),
    ("floor with the electronics, from below", ["P11"] + [k for k in S if k[0] in "EH" and k != "E09"], (0, 0, -1), ["P10", "P01", "E09"]),
    ("rear cover, from behind and above", ["P02"], (-1, 0, 1), ["P10", "E09", "P01", "P06", *BOLT, *BENCH2, *SCREWS2, *STOP2, "B02.1", "B02.2", *motor(1), *motor(2)]),
]

SHORT_KEY = 25                   # mm behind the head that the short leg of a hex key and a finger need
# What is on the same piece when a group of screws is tightened: the module, the tower, or the open floor.
MODULE = {k: {*motor(k)} for k in (1, 2)}
TOWER = {"P01", "B18.1", *HOLLOW, *BENCH1, "P21", "B06.4", *(k for k in BENCH2 if k[0] != "F")}
INNER = {"P06", "P22", "B06.2", "B08", "N01"}
ARM = TOWER | MODULE[1] | MODULE[2] | INNER | {k for k in CASE if k[0] != "F"}
FULL_ARM = ARM | {*WHEEL, "P16", "B12", "B06.3", "P17", *LID}
RAILS = {"G01.1", "G01.2"}
FLOOR = {"P11", "P23", "H01", "H02"} | RAILS | {k for k in S if k[0] in "EH" and k != "E09"}
CLOSED = FULL_ARM | {"P10", "E09"} | FLOOR
KEY_ORDER = {
    "encoder clip to cradle": MODULE[1] | MODULE[2],
    "pulley and magnet cap to motor bell": {f"{k}.{i}{s}" for i in (1, 2) for k, s in (("B03", "s"), ("B03", "r"), ("P04", ""), ("P12", ""), ("B04", ""))},
    "motor to cradle, two washers": MODULE[1] | MODULE[2],
    "central bench to tower": {"P01", *HOLLOW, *BENCH1} | MODULE[1],
    "stop ring to hollow shaft": {"P01", *HOLLOW, *BENCH1, "P21"} | MODULE[1],
    "rear bench to tower": TOWER | MODULE[1] | MODULE[2] | {"P06"},
    "bearing keeper to rear bench": {k for k in BENCH2 if k[0] != "F"},
    "cradle to tower, through the belt slot": TOWER | MODULE[1] | MODULE[2] | INNER,
    "through the inner shaft": FULL_ARM, "through the elbow post": FULL_ARM,
    "idler of the elbow belt": FULL_ARM,
    "link 1 to its hollow shaft": ARM,
    "lid to case of link 1": FULL_ARM,
    "base to tower, from below": FULL_ARM | {"P10"},
    "floor to brass spacer": {"P11", "H01", "H02"},
    "foot to rail": RAILS | {f"P{k}.{m}" for k in (14, 15) for m in (1, 2)},
    "floor to rail": {"P11", "H01", "H02"} | RAILS,
    "crosspiece to rail": {"P11", "P23", "H01", "H02"} | RAILS, "floor to crosspiece": {"P11", "P23", "H01", "H02"} | RAILS,
    "ODrive to floor": FLOOR, "Raspberry Pi to floor": FLOOR - {"E04", "E13"}, "relay to floor": FLOOR - {"E02"},
    "brake resistor to spacer": FLOOR - {"E02"},                       # both go in before the drive, which hangs over them
    "floor to housing": CLOSED,
    "rear cover to tower": CLOSED | {"P02"},
}


def blocked_screws():
    with open(OUT.with_name("screws.csv"), newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    found = {"blocked": {}, "short key": {}}
    for row in rows:
        gaps = dict(hit.split("@") for hit in row["in_the_way_of_the_key"].split())
        near = {part: int(gap) for part, gap in gaps.items() if part in KEY_ORDER[row["where"]]}
        if near:
            kind = "blocked" if min(near.values()) < SHORT_KEY else "short key"
            found[kind].setdefault(row["where"], {})[row["id"]] = near
    return found


def main():
    out = {}
    for name, ids, way, there in STEPS:
        fixed = [(k, S[k].shape, C.bb(S[k].shape)) for k in there]
        hits = {}
        for d in WAY:
            m = [(k, Pos(*(d * w for w in way)) * S[k].shape) for k in ids]
            for a, b, v in C.against([(k, s, C.bb(s)) for k, s in m], fixed)[0]:
                hits.setdefault(f"{a} / {b}", []).append((d, v))
        out[name] = hits
        print("OK " if not hits else "HIT", name, hits or "", flush=True)
    keys = blocked_screws()
    out["screws whose key is blocked"], out["screws that need a short key"] = keys["blocked"], keys["short key"]
    print("HIT" if keys["blocked"] else "OK ", "keys", keys)
    OUT.write_text(json.dumps(out, indent=1))
    sys.exit(any(v for k, v in out.items() if k != "screws that need a short key"))


if __name__ == "__main__":
    main()
