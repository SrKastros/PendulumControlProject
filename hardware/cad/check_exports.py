"""Reopen the checked-in STEP and STL files in millimetres. Run from hardware with Python 3.12.

Compares the bounding boxes *after* the STEP is transformed into print coordinates.
Thresholds are for file transfer and tessellation, not FFF manufacturing tolerances.
"""
import csv
from pathlib import Path

import numpy as np
import trimesh
from build123d import Pos, Rot, import_step

from export import PRINTS, to_bed

ROOT = Path(__file__).resolve().parent.parent
LIMIT_MM = 0.05  # STEP versus STL. Export uses 0.02 mm chordal deflection.
LIMIT_VOLUME = 0.005


def compare(row):
    part = row["id"]
    path = ROOT / "print" / row["file"]
    step = import_step(ROOT / "step" / path.with_suffix(".step").name)
    if not step.is_valid or len(step.solids()) != 1:
        raise ValueError(f"{part} invalid STEP or multiple solids")
    mesh = trimesh.load_mesh(path)
    if not mesh.is_volume or mesh.body_count != 1:
        raise ValueError(f"{part} open, inverted or disconnected STL")
    _, _, up, count, *_ = PRINTS[part]
    if count != int(row["pieces"]):
        raise ValueError(f"{part} wrong quantity")
    box = to_bed(step, up).bounding_box()
    delta = np.max(np.abs(mesh.bounds - np.array([tuple(box.min), tuple(box.max)])))
    dv = abs(mesh.volume / step.volume - 1)
    print(f"{part}  envelope {delta:.5f} mm  volume {100 * dv:.4f} %", flush=True)
    if not (delta <= LIMIT_MM and dv <= LIMIT_VOLUME):
        raise ValueError(f"{part} STEP/STL mismatch")
    return step


def axial_clearance(ring, shaft):
    """Independent check in the unrotated world frame retained by STEP."""
    minimum = 1.4  # mm, ordinary pair in check_gaps.py
    for angle in (0, 7.5, 22.5, 41.5, 90, 135):
        gap = ring.distance_to(Rot(angle, 0, 0) * shaft)
        print(f"P21/P06 at {angle:g} deg  {gap:.5f} mm")
        if not gap >= minimum:
            raise ValueError("P21/P06 nominal clearance below target")
    # Isolated sensitivity study. A displaced shaft is not the nominal assembly.
    for dx in (-0.1, 0.1):
        gap = ring.distance_to(Pos(dx, 0, 0) * shaft)
        print(f"P21/P06 study at X {dx:+.1f} mm  {gap:.5f} mm  margin {gap - minimum:+.5f} mm")


if __name__ == "__main__":
    with (ROOT / "printed_parts.csv").open(encoding="utf-8", newline="") as table:
        rows = list(csv.DictReader(table))
    if sorted(r["id"] for r in rows) != sorted(PRINTS):
        raise SystemExit("Incomplete or duplicate print manifest")
    saved = {}
    for entry in rows:
        solid = compare(entry)
        if entry["id"] in ("P21", "P06"):
            saved[entry["id"]] = solid
    axial_clearance(saved["P21"], saved["P06"])
    print(len(rows), "designs,", sum(int(r["pieces"]) for r in rows), "prints with the coupon")
