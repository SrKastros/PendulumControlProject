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

IDLER = ["B14", "B15", "B16", "N05", *FASTENERS["idler of the elbow belt"]]

ENCODER = {i: [f"P03.{i}", f"B03.{i}s", f"B03.{i}r", f"P04.{i}", f"P12.{i}", f"B04.{i}"] for i in (1, 2)}

N_P06, N_P09 = [f"N{k:02d}" for k in (1, 2, 3, 4)], [f"N{k:02d}" for k in (6, 7, 8, 9)]
LID = ["P08", "B07.2", "B07.4"]
FOREARM = ["P09", "B13", "B18.2", "B17", *N_P09, *FASTENERS["link 2 to its metal hub"], *FASTENERS["hub of link 2 to the end of its shaft"]]
FRONT = [*FOREARM, *LID, "B09.1", "B09.2", "B12", "B13c", "B11.2", "B11.3", "B10.2", "B11.4"]

STEPS = [  # name, what moves, direction it comes from, what is already there
    ("quill into the tower, from behind", ["P05", "B07.1"], (-1, 0, 0), ["P01", "B01.1", "B01.2"]),
    ("encoder board into the cradle, from behind", ["B05.1", "P13.1"], (-1, 0, 0), ENCODER[1]),
    ("motor 1 into the tower, from behind", motor(1), (-1, 0, 0), ["P01", "B01.1", "B01.2", "P05", "B07.1"]),
    ("inner shaft with its pulley, from behind", ["B08", "B08c", "B18.1", "P06", *N_P06, "B10.1", *FASTENERS["pulley of motor 2 to its metal hub"]], (-1, 0, 0),
     ["P01", "P05", "B07.1", "B02.1", *motor(1)]),
    ("motor 2 into the tower, from behind", motor(2), (-1, 0, 0), ["P01", "P05", "B08", "P06", "B02.1", *motor(1)]),
    ("case of link 1 with the O-ring, from the front", ["P07", "B07.3", "B06", *IDLER], (1, 0, 0), ["P01", "P05", "B01.1", "B08"]),
    ("on the bench: link 2 over shaft and metal hub, from behind", ["P09"], (-1, 0, 0), ["B13", "B18.2"]),
    ("on the bench: lid onto the elbow shaft, from behind", LID, (-1, 0, 0), [*FOREARM, "B10.2", "B11.4"]),
    ("on the bench: pulley onto the elbow shaft, from behind", ["B09.2", "B11.3"], (-1, 0, 0), [*FOREARM, *LID]),
    ("on the bench: clip into the elbow shaft, from the side", ["B13c"], (0, 0, -1), [*FOREARM, *LID, "B09.2"]),
    ("lid with link 2, both pulleys and the belt, from the front", FRONT, (1, 0, 0),
     ["P01", "P07", "B07.3", "B08", "B11.1", *IDLER, *FASTENERS["link 1 to quill"]]),
    ("tower onto the base", ["P01"], (0, 0, 1), ["P10"]),
    ("floor with the electronics, from below", ["P11"] + [k for k in S if k[0] in "EH" and k != "E09"], (0, 0, -1), ["P10", "P01", "E09"]),
    ("rear cover, from behind and above", ["P02"], (-1, 0, 1), ["P10", "E09", "P01", "P06", "B08", "B02.1", "B02.2", *motor(1), *motor(2)]),
]

SHORT_KEY = 25                   # mm behind the head that the short leg of a hex key and a finger need
# What is on the same piece when a group of screws is tightened: the module, the tower, or the open floor.
MODULE = {k: {*motor(k)} for k in (1, 2)}
TOWER = {"P01", "B01.1", "B01.2", "P05", "B07.1"}
ARM = TOWER | MODULE[1] | MODULE[2] | {"P06", "B18.1", *N_P06, "B08", "B10.1", "P07", "B07.3", "N05", "B14", "B15", "B16", "B06"}
FULL_ARM = ARM | {"B11.1"} | {k for k in FRONT if k[0] != "F"}
RAILS = {"G01.1", "G01.2"}
FLOOR = {"P11", "H01", "H02"} | RAILS | {k for k in S if k[0] in "EH" and k != "E09"}
CLOSED = FULL_ARM | {"P10", "E09"} | FLOOR
KEY_ORDER = {
    "encoder clip to cradle": MODULE[1] | MODULE[2],
    "pulley and magnet cap to motor bell": {f"{k}.{i}{s}" for i in (1, 2) for k, s in (("B03", "s"), ("B03", "r"), ("P04", ""), ("P12", ""), ("B04", ""))},
    "motor to cradle, two washers": MODULE[1] | MODULE[2],
    "cradle to tower, through the belt slot": TOWER | MODULE[1] | MODULE[2] | {"P06", "B18.1", *N_P06, "B08", "B10.1"},
    "pulley of motor 2 to its metal hub": {"P06", *N_P06, "B18.1", "B08", "B08c"},
    "idler of the elbow belt": FULL_ARM,
    "link 1 to quill": ARM,
    "lid to case of link 1": FULL_ARM,
    "link 2 to its metal hub": {"P09", "B13", "B18.2", *N_P09}, "hub of link 2 to the end of its shaft": FULL_ARM,
    "base to tower, from below": FULL_ARM | {"P10"},
    "floor to brass spacer": {"P11", "H01", "H02"},
    "foot to rail": RAILS | {f"P{k}.{m}" for k in (14, 15) for m in (1, 2)},
    "floor to rail": {"P11", "H01", "H02"} | RAILS,
    "ODrive to floor": FLOOR, "Raspberry Pi to floor": FLOOR - {"E04", "E13"}, "relay to floor": FLOOR,
    "brake resistor to spacer": FLOOR,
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
