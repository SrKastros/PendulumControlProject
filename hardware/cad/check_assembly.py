"""Can the parts be put together? Moves each group along its way in, in the order of docs/build.md, and looks for collisions.

    python check_assembly.py        writes ../analysis/results/assembly_path.json
"""
import json
from pathlib import Path

from build123d import Pos

import assembly as A
import collide as C

OUT = Path(__file__).resolve().parent.parent / "analysis" / "results" / "assembly_path.json"
S = {i.id: i for i in A.build_all()}
WAY = [2, 5, 10, 20, 35, 55, 80, 120]


def motor(i):
    return [f"P03.{i}", f"B03.{i}s", f"B03.{i}r", f"P04.{i}", f"B04.{i}", f"B05.{i}"]


FASTENERS = {f["where"]: [] for f in A.FASTENERS}
for item, f in zip([i for i in A.ITEMS if i.kind == "fastener"], A.FASTENERS, strict=True):
    FASTENERS[f["where"]].append(item.id)

STEPS = [  # name, what moves, direction it comes from, what is already there
    ("quill into the tower, from behind", ["P05", "B07.1"], (-1, 0, 0), ["P01", "B01.1", "B01.2"]),
    ("motor 1 into the tower, from behind", motor(1), (-1, 0, 0), ["P01", "B01.1", "B01.2", "P05", "B07.1"]),
    ("inner shaft with its pulley, from behind", ["B08", "P06", "N01", "B10.1", *FASTENERS["clamp of the 120-tooth pulley"]], (-1, 0, 0),
     ["P01", "P05", "B07.1", "B02.1", *motor(1)]),
    ("motor 2 into the tower, from behind", motor(2), (-1, 0, 0), ["P01", "P05", "B08", "P06", "B02.1", *motor(1)]),
    ("rear cover", ["P02"], (-1, 0, 0), ["P01", "P06", "B08", "B02.1", "B02.2", *motor(1), *motor(2)]),
    ("case of link 1 with the O-ring, from the front", ["P07", "B07.3", "B06"], (1, 0, 0), ["P01", "P05", "B01.1", "B08"]),
    ("pulleys, belt and elbow shaft into link 1", ["B09.1", "B09.2", "B12", "B13", "B10.3"], (1, 0, 0),
     ["P07", "B07.3", "B08", "B11", *FASTENERS["link 1 to quill"]]),
    ("lid of link 1", ["P08", "B07.2", "B07.4"], (1, 0, 0), ["P07", "B08", "B13", "B09.1", "B09.2", "B12", "B10.2", "B10.4"]),
    ("link 2", ["P09"], (1, 0, 0), ["P08", "B13", "B07.4"]),
    ("tower onto the base", ["P01", "P02"], (0, 0, 1), ["P10"]),
    ("floor with the electronics, from below", ["P11"] + [k for k in S if k[0] in "EH" and k != "E09"], (0, 0, -1), ["P10", "P01", "E09"]),
]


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
    OUT.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
