"""Writes the cable table from the drawn cables and compares the parts list with the model.

Usage: python lists.py
"""
import csv
import re
import sys
from collections import Counter
from pathlib import Path

import assembly as A

HARDWARE = Path(__file__).resolve().parent.parent
# Extra length from the wiring guide for the opening between the tower and the floor.
# These loops and the branches of W6 and W10 are not swept in the CAD model.
SERVICE_LOOPS = {"W1", "W2", "W3", "W4", "W10", "W11"}


def write_cables():
    keys = ("id", "name", "ends", "spec", "od", "route_mm", "cut_mm", "bend_mm")
    order = lambda row: (int(re.search(r"\d+", row["id"])[0]), row["id"])       # noqa: E731
    with open(HARDWARE / "electrical/cables.csv", "w", newline="", encoding="utf-8") as file:
        out = csv.DictWriter(file, (*keys, "service_mm", "total_mm"), lineterminator="\n")
        out.writeheader()
        for row in sorted(A.HARNESS, key=order):
            service = 100 if row["id"] in SERVICE_LOOPS else 0
            out.writerow({**{key: row[key] for key in keys}, "service_mm": service,
                          "total_mm": row["cut_mm"] + service})


def differences(items):
    """Bodies that no line of the parts list covers, and screws whose number differs."""
    with open(HARDWARE / "parts.csv", newline="", encoding="utf-8") as file:
        parts = list(csv.DictReader(file))
    known = {key for part in parts for key in part["model"].split("/") if key}
    known |= {f"P{n:02d}" for n in range(1, 24)}
    bad = [f"{i.id} {i.name}: not in the list" for i in items
           if not any(re.fullmatch(re.escape(key) + r"[.\dsrc]*", i.id) for key in known)]
    head = {"csk": "countersunk"}
    drawn = Counter(f"Screw {f['size']} x {f['length']:g} {head.get(f['head'], f['head'])}" for f in A.FASTENERS)
    listed = {part["item"]: int(part["quantity"]) for part in parts if part["item"].startswith("Screw ")}
    bad += [f"{key}: {drawn.get(key, 0)} drawn, {listed.get(key, 0)} listed"
            for key in sorted(set(drawn) | set(listed)) if drawn.get(key) != listed.get(key)]
    into = Counter(f["into"].split(" in ")[0].replace("M5 ", "") for f in A.FASTENERS)
    print("inserts and nuts:", dict(into))
    pieces = Counter(re.split(r"[.]|(?<=\d)[src]", i.id)[0] for i in items
                     if i.kind != "fastener" and not i.id.endswith("c"))
    for part in parts:
        keys = [key for key in part["model"].split("/") if re.fullmatch(r"[BGHE]\d+", key)]
        if len(keys) == 1 and keys[0] in pieces:
            count = pieces[keys[0]] // (2 if keys[0] == "B03" else 1)
            if count != int(part["quantity"]):
                bad.append(f"{part['item']}: {count} drawn, {part['quantity']} listed")
    return bad


if __name__ == "__main__":
    ITEMS = A.build_all()
    write_cables()
    problems = differences(ITEMS)
    print("\n".join(problems) or "the parts list agrees with the model")
    sys.exit(bool(problems))
