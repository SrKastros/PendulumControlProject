"""Writes the files to print and to open in CAD. Usage: python export.py OUT [assembly]

OUT/stl    printed parts, already turned to the side they are printed on, in millimetres
OUT/step   the same parts as solids, in the frame of the robot
OUT/double_pendulum.step   the whole robot with named bodies (only with "assembly")
OUT/printed_parts.csv      size, volume, plastic and overhang of each print
"""
import csv
import math
import sys
from functools import partial
from pathlib import Path

import numpy as np
from build123d import Color, Compound, Pos, Rot, export_step, export_stl

import assembly as A
import params as p
import parts as P

# id: file name, function, direction in the model that points up on the printer, pieces, infill in percent, walls
PRINTS = {
    "P00": ("test_piece", P.coupon, "+x", 1, 100, 4),
    "P01": ("tower", P.p01_tower, "-x", 1, 30, 5),
    "P02": ("rear_cover", P.p02_cover, "+x", 1, 20, 3),
    "P03": ("motor_cradle", P.p03_cradle, "+y", 2, 100, 6),
    "P04": ("motor_pulley_32", P.p04_motor_pulley, "+x", 2, 100, 4),
    "P05": ("hollow_shaft_120", P.p05_quill, "+x", 1, 100, 6),
    "P06": ("inner_shaft_120", P.p06_inner_shaft, "+x", 1, 100, 6),
    "P07": ("link1_case", P.p07_link1, "+x", 1, 100, 6),
    "P08": ("link1_lid", P.p08_lid, "-x", 1, 100, 6),
    "P09": ("link2", P.p09_link2, "-x", 1, 100, 6),
    "P10": ("base_housing", P.p10_base, "-z", 1, 20, 4),
    "P11": ("base_floor", P.p11_floor, "+z", 1, 30, 4),
    "P12": ("magnet_cap", P.p12_magnet_cap, "-x", 2, 100, 4),
    "P13": ("encoder_clip", P.p13_encoder_clip, "-x", 2, 100, 4),
    "P14": ("rail_foot", P.p14_foot, "+z", 2, 40, 5),
    "P15": ("rail_foot_mirrored", partial(P.p14_foot, True), "+z", 2, 40, 5),
    "P16": ("elbow_belt_pulley_60", partial(P.p16_pulley60, .3), "-x", 1, 100, 4),
    "P17": ("elbow_hub_cap", P.p17_elbow_cap, "-x", 1, 100, 4),
    "P18": ("central_bench", P.p18_central_bench, "+x", 1, 100, 5),
    "P19": ("rear_bench", P.p19_rear_bench, "+x", 1, 100, 5),
    "P20": ("bearing_keeper", P.p20_bearing_keeper, "+x", 1, 100, 4),
    "P21": ("hollow_shaft_stop_ring", P.p21_hollow_stop, "+x", 1, 100, 4),
    "P22": ("inner_shaft_stop_cap", P.p22_inner_stop, "+x", 1, 100, 4),
    "P23": ("rail_crosspiece", P.p23_crosspiece, "+z", 1, 100, 5),
}
TURN = {"+x": Rot(0, -90, 0), "-x": Rot(0, 90, 0), "+y": Rot(90, 0, 0), "+z": Rot(), "-z": Rot(180, 0, 0)}
BED = (220.0, 220.0, 250.0)
GROUPS = dict(base="Base and tower", link1="Link 1 with its hollow shaft", inner="Inner shaft", link2="Link 2",
              rotor1="Rotor of motor 1", rotor2="Rotor of motor 2")


def to_bed(shape, up):
    """Turned so that it stands on z = 0, centred."""
    turned = TURN[up] * shape
    box = turned.bounding_box()
    return Pos(-box.center().X, -box.center().Y, -box.min.Z) * turned


def overhang(path):
    """Area of the faces that hang by more than 50 degrees from vertical, without the first layer, in mm2."""
    import trimesh
    mesh = trimesh.load(path)
    low = mesh.triangles[:, :, 2].max(axis=1) < 0.05
    hang = mesh.face_normals[:, 2] < -math.sin(math.radians(50))
    return float(mesh.area_faces[hang & ~low].sum()), float(mesh.area_faces[low].sum()), mesh.is_watertight


def export_parts(out):
    (out / "stl").mkdir(parents=True, exist_ok=True)
    (out / "step").mkdir(parents=True, exist_ok=True)
    rows = []
    for key, (name, make, up, count, infill, walls) in PRINTS.items():
        shape = make()
        shape.label = f"{key} {name}"
        file = f"{key}_{name}" + (f"_x{count}" if count > 1 else "")
        export_step(shape, str(out / "step" / f"{file}.step"))
        bed = to_bed(shape, up)
        size = np.array(tuple(bed.bounding_box().size))
        assert len(bed.solids()) == 1 and bed.is_valid, key
        assert (size <= BED).all(), f"{key} does not fit the printer: {size}"
        stl = out / "stl" / f"{file}.stl"
        export_stl(bed, str(stl), tolerance=0.02, angular_tolerance=0.15)
        hang, first, closed = overhang(stl)
        assert closed, f"{key}: the mesh is open"
        skin = min(1.0, bed.area * walls * 0.45 * 0.8 / bed.volume)      # share of walls, top and bottom: a planning figure
        grams = shape.volume * p.DENSITY["petg"] * (skin + (1 - skin) * infill / 100)
        rows.append(dict(id=key, file=f"{file}.stl", pieces=count, size_mm=" x ".join(f"{v:.1f}" for v in size), infill_percent=infill,
                         walls=walls, solid_g=round(shape.volume * p.DENSITY["petg"], 1), estimated_g=round(grams, 0),
                         first_layer_cm2=round(first / 100, 1), overhang_cm2=round(hang / 100, 1)))
        print(rows[-1], flush=True)
    with open(out / "printed_parts.csv", "w", newline="", encoding="utf-8") as file:
        table = csv.DictWriter(file, rows[0], lineterminator="\n")
        table.writeheader()
        table.writerows(rows)
    print("filament without supports, estimate:", sum(r["estimated_g"] * r["pieces"] for r in rows), "g")


def export_assembly(out):
    groups = {}
    for item in A.build_all():
        body = Compound(list(item.shape.solids()))
        body.label = f"{item.id} {item.name}"
        body.color = Color(0.66, 0.83, 0.93, 0.3) if item.mat == "pc" else Color(item.color)
        groups.setdefault(item.group, []).append(body)
    top = Compound(label="Double pendulum, revision L", children=[Compound(label=GROUPS[g], children=v) for g, v in groups.items()])
    file = out / "double_pendulum.step"
    export_step(top, str(file))
    print("assembly:", sum(map(len, groups.values())), "bodies,", file.stat().st_size // 10**6, "MB")


if __name__ == "__main__":
    OUT = Path(sys.argv[1])
    export_parts(OUT)
    if "assembly" in sys.argv[2:]:
        export_assembly(OUT)
