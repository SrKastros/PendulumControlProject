"""Writes docs/strength.md from the stress results. Usage: python report.py"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAMES = {
    "P01": "Tower", "P03": "Motor cradle", "P04": "Motor pulley", "P05": "Quill", "P06": "Pulley of motor 2",
    "P07": "Link 1, case alone", "P07_P08": "Link 1, case and lid as one piece", "P09": "Link 2", "P10": "Base housing",
    "P11": "Base floor"}
HEAD = """# Does it hold?

Calculated, never measured. Written by `hardware/analysis/report.py` from the results in
[`hardware/analysis/results`](../hardware/analysis/results). Have someone qualified check it before you use
the robot.

**Answer:** every loaded printed part stays below its limit in the cases below. If something stops the arm at full
speed, link 2 is meant to break first, and the front sheet is meant to keep the pieces in. Nobody has tested either.

## How

- **Printed parts:** linear finite elements with ten-node tetrahedra (`stress.py`, `fem.py`), PETG with a stiffness
  of 1600 MPa. Every case is solved on two meshes. The last column says how much the peak changed.
- **Limits:** 30 MPa along the layers and 15 MPa across them are the assumed strengths of printed PETG. Loads that
  are always there may use a fifth of that (6 and 3 MPa), rare ones half (15 and 7.5 MPa).
- **Shafts, bearings, screws, belts and standing:** hand calculations in
  [`calculations.md`](../hardware/analysis/results/calculations.md), written by `calc.py`.
- **Not included:** fatigue, creep, heat, bad layer bonding, print defects, the preload of screws around their holes,
  and the shock of an impact in the printed parts. The factors above are meant to cover them, but no test shows it.

## Printed parts

| Part | Load | Along layers, MPa | Limit | Across layers, MPa | Limit | Bends, mm | Peak changed with the finer mesh |
| --- | --- | --- | --- | --- | --- | --- | --- |
"""
TAIL = """
The peaks sit in sharp inner corners, where a finer mesh always shows a little more. A change above about 30 % means
that the number is a guide, not a result. Look at those places first when you inspect the arm.

"Hand" is a person who pulls the tip of link 2 with 20 N (2 kg). "5 A" is the full current of a motor against a
blocked link.

## What the study changed

| Found | Corrected |
| --- | --- |
| The motor cradle reached 10.4 MPa along and 4.6 MPa across the layers under constant load, against limits of 6 and 3 | Reinforced at that place and studied again: the table above |
| The case of link 1 reached 19.2 and 11.8 MPa when pulled by hand, against 15 and 7.5 | Reinforced at that place and studied again: the table above |
| The elbow belt had no way to be tightened | Arm 0.3 mm shorter, and an idler with a slot |

## If the arm is stopped at full speed

At 16 rad/s the arm holds 0.51 J. Stopped by a rigid object at the tip, it would push with about 190 N, found from the
stiffness of the arm. That is about ten times the hand load, so **link 2 breaks** close to the elbow shaft. The
supervisor stops the motors, but it cannot take the energy out. So:

- Keep the sheet in front mounted, and keep 0.5 m clear at the sides, above and behind.
- After any crash, throw link 2 away and look at link 1 with a lamp, even if they look intact.

## What to look at

Before each session: white lines or cracks at the elbow end of link 1, at the clamp of link 2 and at the arms of both
motor cradles. Printed PETG gets weaker with time and heat. Replace links 1 and 2 after a year of use or after the first
crash.
"""


def main():
    rows = []
    for part, name in NAMES.items():
        for case in json.loads((HERE / f"results/stress_{part}.json").read_text()):
            if not case["ok"]:
                raise SystemExit(f"{part} fails: {case['case']}")
            limit, change = case["limit"], max(abs(case["change"]["tension"]), abs(case["change"]["across"]))
            low = case["tension"] < .15 * limit["along"] and case["across"] < .15 * limit["across"]
            rows.append(f"| {part.replace('_', ' + ')} {name} | {case['case']} | {case['tension']:.1f} | {limit['along']:g} "
                        f"| {case['across']:.1f} | {limit['across']:g} | {case['displacement']:.2f} "
                        f"| {'very low stress' if low else f'{change:.0f} %'} |")
    (HERE.parent.parent / "docs/strength.md").write_text(HEAD + "\n".join(rows) + "\n" + TAIL)


if __name__ == "__main__":
    main()
