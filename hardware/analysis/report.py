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

Calculated, never measured. Written by `hardware/analysis/report.py` from the results in
[`hardware/analysis/results`](../hardware/analysis/results). Have someone qualified check it before you use
the robot.

**Answer:** every loaded printed part stays below its limit in the cases below. If something stops the arm at full
speed, link 2 is meant to break first, and its piece can fly 2 m to the side. Nobody has tested it.

## How

- **Printed parts:** linear finite elements with ten-node tetrahedra (`stress.py`, `fem.py`), PETG with a stiffness
  of 1600 MPa. Every case is solved on two meshes, finer at the peaks. The last column says how much each peak changed.
- **Limits:** 30 MPa along the layers and 15 MPa across them are the assumed strengths of printed PETG. Loads that
  are always there may use a fifth of that (6 and 3 MPa), rare ones half (15 and 7.5 MPa).
- **Shafts, bearings, screws, belts and standing:** hand calculations in
  [`calculations.md`](../hardware/analysis/results/calculations.md), written by `calc.py`.
- **Not included:** fatigue, creep, heat, bad layer bonding, print defects, the preload of screws around their holes,
  and the shock of an impact in the printed parts. The factors above are meant to cover them, but no test shows it.

## Printed parts

| Part | Load | Along layers, MPa | Limit | Across layers, MPa | Limit | Bends, mm | Along / across, change with the finer mesh |
| --- | --- | --- | --- | --- | --- | --- | --- |
"""
TAIL = """
A change above about 20 % means that the number is a guide, not a result. Look at those places first when you inspect
the arm. The case of link 1 alone is the worst case, as if its lid did not help at all. The real part lies between it and
the case with a bonded lid.

P15 is the mirror image of P14. The encoder clip (P13) was not studied: it carries only a board. The lip of the magnet cap (P12)
is calculated by hand in the [table of calculations](../hardware/analysis/results/calculations.md).

"Hand" is a person who pulls the tip of link 2 with 20 N (2 kg). "5 A" is the full current of a motor against a
blocked link.

## What the study changed

| Found | Corrected |
| --- | --- |
| The motor cradle reached 10.4 MPa along and 4.6 MPa across the layers under constant load, against limits of 6 and 3 | Reinforced at that place and studied again: the table above |
| The case of link 1 reached 19.2 and 11.8 MPa when pulled by hand, against 15 and 7.5 | Reinforced at that place and studied again: the table above |
| A second study with elements of 0.5 mm at the peaks: the tower reached 8.4 and 6.2 MPa where the pads of the motors end next to the wall, against limits of 6 and 3 | The pads run on into the wall, and the inner edge is rounded with 4 mm. Same fine study: 2.7 and 1.3 |
| The same fine study: the walls of link 1 reached 8.7 MPa across the layers where they meet the floor, against 7.5 | Inner edge rounded with 6 mm. Same fine study: 6.5 |
| The motor cradle came to 2.97 MPa across the layers, against 3, at the square end of the groove for the motor's wires | That end is round. Fine study: 2.0 |
| Without the frame of the old front screen the robot tips over with 4 N at the tip of the raised arm | Two rails of 500 mm across the base, with a printed foot and rubber on each end: 9.3 N to the front, 11.4 N to the back, 17.9 N to the side. That covers its own motion and a bump, not a person who leans on it |
| A fine study of the floor with those loads: 15.3 and 8.6 MPa beside a rear screw post, against limits of 15 and 7.5 | The rim of the floor now runs round the two rear posts, and a fifth screw holds the floor to the rear rail beside the weak one. Fine study: 9.9 and 4.4 |
| The first feet reached 84 mm to the front. Their lever twisted the floor to 10.2 MPa while standing, against 6, and to 16.9 MPa while tipping, against 15 | Feet of 70 mm and four screws instead of two at the front rail: 4.5 and 7.5 MPa |
| A printed shaft of 8 mm would see 44 MPa across its layers, against 7.5 | Printed shafts of 15, 25 and 35 mm. The pulley is part of the shaft or of the link, and a steel M5 runs through the two thinner ones |
| The first link 2 with its pulley in one piece reached 16.2 and 11.0 MPa beside its head, against 15 and 7.5 | That place is solid now: the table above |
| In revision I, the case "hand sideways, arm straight" had a moment with the wrong sign, which took load away | Corrected, and every part of the arm studied again: the table above |
| Revision J: every belt pulled 10 to 12.5 mm beside its bearing, and the owner saw that the pulleys had no support of their own | Each pulley turns round its bearing, held by a bench screwed to the tower or by the lid of link 1: 1.8, 2.3 and 3.0 mm |
| With that, the first case of link 1 reached 14.5 MPa along and 7.0 MPa across the layers at the foot of the elbow post and at the shoulder, against 15 and 7.5 | Both places got a cone at their foot and were studied again: the table above |
| Revision K: the two rails were joined only by the floor, and each foot was held by one screw | A printed crosspiece makes them an H, with a saddle round each rail and six screws, and each foot has a second screw from the side. The crosspiece is studied as if it carried the twist of the rails alone, the floor as if the crosspiece did not help |
| Its first saddle of 5 mm reached 5.7 MPa while standing, against 6 | 6 mm: the table above |
| The elbow belt had no way to be tightened | Arm 0.3 mm shorter, and an idler with a slot |

## If the arm is stopped at full speed

At 16 rad/s the arm holds 0.46 J. Stopped by a rigid object at the tip, it would push with about 190 N, found from the
stiffness of the arm. That is about ten times the hand load and close to all the strength assumed for the plastic, so
**expect link 2 to break**. The
supervisor stops the motors, but it cannot take the energy out. So:

- Wear safety glasses, stand behind the robot and keep everybody 2.5 m away at the sides: a piece flies in the plane of
  the arm, and no screen stops it.
- After any crash, throw link 2 away and look at link 1 with a lamp, even if they look intact.

## What to look at

Before each session: white lines or cracks at the elbow end of link 1, at the head of link 2 and at the arms of both
motor cradles. Printed PETG gets weaker with time and heat. Replace links 1 and 2 after a year of use or after the first
crash.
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
