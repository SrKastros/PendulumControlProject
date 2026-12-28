"""Mass, centre of mass and inertia of every moving group, from the CAD volumes and the listed masses.

Writes mass_properties.json. Printed parts count as solid PETG: the arm is printed at 100 % infill, the housings weigh less in reality.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import assembly as A  # noqa: E402
import params as p  # noqa: E402
from parts import motor_loc  # noqa: E402


def inertia_x(shape):
    """Volume, centre and second moment about the x axis through the centre, in mm."""
    v = i = 0.0
    c = [0.0, 0.0, 0.0]
    sol = shape.solids()
    for s in sol:
        v += s.volume
        q = s.center()
        c = [a + s.volume * b for a, b in zip(c, tuple(q))]
    c = [a / v for a in c]
    for s in sol:
        q = s.center()
        i += s.matrix_of_inertia[0][0] + s.volume * ((q.Y - c[1]) ** 2 + (q.Z - c[2]) ** 2)
    return v, c, i


def group(names, axis):
    m = 0.0
    mc = [0.0, 0.0, 0.0]
    rows = []
    for i in A.ITEMS:
        if i.group in names:
            v, c, ix = inertia_x(i.shape)
            g = i.grams()
            rows.append((g, c, ix * g / v))
            m += g
            mc = [a + g * b for a, b in zip(mc, c)]
    com = [a / m for a in mc]
    about = sum(ix + g * ((c[1] - axis[0]) ** 2 + (c[2] - axis[1]) ** 2) for g, c, ix in rows)
    own = about - m * ((com[1] - axis[0]) ** 2 + (com[2] - axis[1]) ** 2)
    return dict(mass_kg=m / 1e3, com_mm=com, inertia_axis_kgm2=about * 1e-9, inertia_com_kgm2=own * 1e-9)


def main():
    A.build_all()
    r = {k: group((k,), ax) for k, ax in (("link1", (0, 0)), ("inner", (0, 0)), ("link2", (0, -p.L1)), ("base", (0, 0)))}
    for i in (1, 2):
        q = motor_loc(i).position
        r[f"rotor{i}"] = group((f"rotor{i}",), (q.Y, q.Z))
    r["geometry"] = dict(L1_m=p.L1 / 1e3, L2_m=p.L2 / 1e3, ratio=p.RATIO, table_z_m=p.TABLE / 1e3)
    r["printed_g"] = {i.id: round(i.grams(), 1) for i in A.ITEMS if i.id.startswith("P")}
    (HERE / "mass_properties.json").write_text(json.dumps(r, indent=1))
    for k, v in r.items():
        print(k, v)


if __name__ == "__main__":
    main()
