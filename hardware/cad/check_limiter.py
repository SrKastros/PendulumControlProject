"""Compare E12 clearances in the existing design and a local layout study.

Uses the 15 mm design rule from docs/wiring.md. The hot body includes the
vendor STEP encapsulation, excluding the two cylindrical lead extensions.
The study changes no production file, print or control model.
"""
import argparse
from pathlib import Path

from build123d import Pos, import_step

import assembly as A
import boards
import params as p
import parts as P

STEP = Path(__file__).resolve().parents[1] / "step"
MINIMUM = 15.0


def gap(a, b):
    return min(x.distance_to(y) for x in a.solids() for y in b.solids())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--study", action="store_true", help="check the alternative layout only")
    args = parser.parse_args()
    hot = Pos(*P.NTC0) * boards.limiter()[0][0]
    relay = Pos(P.RELAY0[0], P.RELAY0[1] + 8, p.FLOOR_Z + .3)
    fixed = {"P11": import_step(STEP / "P11_base_floor.step"),
             "P10": import_step(STEP / "P10_base_housing.step"),
             "E07 case": relay * boards.relay()[0][0]}
    routes = {key: (points, d) for key, _, points, d, *_ in P.cable_routes()}
    for key in ("W6", "W7a"):
        points, d = routes[key]
        fixed[key] = A.wire(points, d, r=5 * d)[0]
    points, d = routes["W7b"]
    z = p.FLOOR_Z
    # Keep the endpoints. Bring the vertical run closer to the centre of the base.
    study = [points[0], (-33, 46, z + 6), (-32, 34.5, z + 14),
             (-32, 34.5, z + 60), *points[4:]]
    source, path = (Pos(0, 0, 2) * hot, study) if args.study else (hot, points)
    label = "study" if args.study else "current"
    wire, length, bend = A.wire(path, d, r=5 * d)
    print(f"{label} W7b length {length:.3f} mm, minimum bend radius {bend:.3f} mm")
    distances = {key: gap(source, target) for key, target in {**fixed, "W7b": wire}.items()}
    for key, distance in distances.items():
        print(f"{label} E12 to {key} {distance:.3f} mm (margin {distance - MINIMUM:+.3f} mm)")
    failed = {key for key, distance in distances.items() if not distance >= MINIMUM}
    if failed:
        raise SystemExit(f"{label} below design minimum: {sorted(failed)}")


if __name__ == "__main__":
    main()
