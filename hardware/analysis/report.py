"""Writes docs/strength.md from the stress results. Usage: python report.py"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAMES = {
    "P01": "Tower", "P03": "Motor cradle", "P04": "Motor pulley", "P05": "Hollow shaft", "P06": "Inner shaft",
    "P16": "Front pulley", "P18": "Central bench", "P19": "Rear bench", "P08": "Lid of link 1, alone",
    "P07": "Link 1, case alone", "P07_P08": "Link 1, case and lid as one piece", "P09": "Link 2", "P10": "Base housing",
    "P11": "Base floor",
    "P11_on_its_feet": "Base floor", "P14": "Foot on the rail", "P23": "Crosspiece of the rails"}
HEAD = """# Does it hold?

These tabulated stresses are below the assumed limits. Large changes between meshes, including P11,
leave some margins unresolved. No impact simulation or physical test establishes a breaking force,
fragment trajectory or safe distance. See the [digital audit](es/auditoria-fisica.md).

- **Method:** finite elements on two meshes for the printed parts, hand calculations for
  [shafts, bearings, screws, belts and tipping](../hardware/analysis/results/calculations.md).
- **Limits:** 30 MPa along the layers and 15 MPa across them are assumed for printed PETG. Loads that are always there may use a fifth
  (6 and 3 MPa), rare ones half (15 and 7.5 MPa).
- **Not included:** fatigue, creep, heat, print defects and the shock of an impact.
- **Before each session** look for white lines or cracks at the elbow end of link 1, at the head of link 2 and at the arms of both motor
  cradles. Replace link 2 after any crash, and both links after a year of use.

## Printed parts

| Part | Load | Along layers, MPa | Limit | Across layers, MPa | Limit | Bends, mm | Along / across, change with the finer mesh |
| --- | --- | --- | --- | --- | --- | --- | --- |
"""
TAIL = """
"Hand" is a person who pulls the tip of link 2 with 20 N. "5 A" is the full current of a motor against a blocked link. A change above about
20 % means that the number is a guide, not a result. The case of link 1 alone is the worst case, as if its lid did not help at all.

Written by `hardware/analysis/report.py`.
"""


def main():
    rows = []
    for part, name in NAMES.items():
        for case in json.loads((HERE / f"results/stress_{part}.json").read_text()):
            if not case["ok"]:
                raise SystemExit(f"{part} fails: {case['case']}")
            limit, change = case["limit"], case["change"]
            low = case["tension"] < .15 * limit["along"] and case["across"] < .15 * limit["across"]
            rows.append(f"| {part.removesuffix("_on_its_feet").replace("_", " + ")} {name} | {case['case']} | {case['tension']:.1f} | {limit['along']:g} "
                        f"| {case['across']:.1f} | {limit['across']:g} | {case['displacement']:.2f} "
                        f"| {'very low stress' if low else f'{change["tension"]:+.0f} % / {change["across"]:+.0f} %'} |")
    (HERE.parent.parent / "docs/strength.md").write_text(HEAD + "\n".join(rows) + "\n" + TAIL)


if __name__ == "__main__":
    main()
