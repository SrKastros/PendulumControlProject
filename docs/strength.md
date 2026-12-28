# Does it hold?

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
| P01 Tower | belt tension and 5 A, both motors | 3.5 | 6 | 2.7 | 3 | 0.29 | 40 % |
| P01 Tower | hand, 20 N forward at the tip, arm up | 3.6 | 15 | 2.2 | 7.5 | 0.38 | 22 % |
| P01 Tower | hand, 20 N to the side at the shoulder | 0.2 | 15 | 0.2 | 7.5 | 0.04 | very low stress |
| P03 Motor cradle | belt tension | 3.1 | 6 | 1.6 | 3 | 0.12 | 21 % |
| P03 Motor cradle | belt tension and 5 A | 4.8 | 6 | 2.5 | 3 | 0.18 | 21 % |
| P04 Motor pulley | belt tension and 5 A | 0.7 | 6 | 0.5 | 3 | 0.01 | 26 % |
| P05 Quill | belt tension and 5 A | 0.3 | 6 | 0.1 | 3 | 0.02 | very low stress |
| P05 Quill | hand, 20 N sideways at the tip | 1.9 | 15 | 1.6 | 7.5 | 0.04 | 20 % |
| P06 Pulley of motor 2 | belt tension and 5 A | 0.2 | 6 | 0.1 | 3 | 0.02 | very low stress |
| P07 Link 1, case alone | belt tension | 0.3 | 6 | 0.1 | 3 | 0.01 | very low stress |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, arm straight | 9.8 | 15 | 2.0 | 7.5 | 0.30 | 49 % |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, elbow at 90 degrees | 10.8 | 15 | 7.3 | 7.5 | 5.63 | 19 % |
| P07 Link 1, case alone | hand, 20 N in the plane of the arm | 0.9 | 15 | 0.3 | 7.5 | 0.34 | very low stress |
| P07 + P08 Link 1, case and lid as one piece | belt tension | 0.3 | 6 | 0.1 | 3 | 0.01 | very low stress |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, arm straight | 8.8 | 15 | 1.7 | 7.5 | 0.28 | 60 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, elbow at 90 degrees | 8.9 | 15 | 4.6 | 7.5 | 1.37 | 40 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N in the plane of the arm | 0.8 | 15 | 0.5 | 7.5 | 0.19 | very low stress |
| P09 Link 2 | hand, 20 N sideways at the tip | 11.6 | 15 | 5.3 | 7.5 | 3.08 | 188 % |
| P09 Link 2 | hand, 20 N across the tip in the plane | 2.2 | 15 | 0.5 | 7.5 | 0.58 | very low stress |
| P09 Link 2 | 5 A, link blocked at the tip | 0.4 | 6 | 0.1 | 3 | 0.11 | very low stress |
| P10 Base housing | hand, 20 N forward at the tip, arm up | 8.7 | 15 | 3.6 | 7.5 | 1.33 | 1 % |
| P10 Base housing | stop button pressed with 60 N | 4.6 | 15 | 1.9 | 7.5 | 0.65 | 10 % |
| P11 Base floor | lifted by the base, guard hanging in front | 9.6 | 15 | 4.3 | 7.5 | 1.94 | 4 % |

The peaks sit in sharp inner corners, where a finer mesh always shows a little more. A change above about 30 % means
that the number is a guide, not a result. Look at those places first when you inspect the arm.

"Hand" is a person who pulls the tip of link 2 with 20 N (2 kg). "5 A" is the full current of a motor against a
blocked link.

## What the study changed

| Found | Corrected |
| --- | --- |
| The motor cradle reached 10.4 MPa along and 4.6 MPa across the layers under constant load, against limits of 6 and 3 | Thicker plate and wider ribs: see the table above |
| The case of link 1 reached 19.2 and 11.8 MPa when pulled by hand, against 15 and 7.5 | Thicker rear wall and larger fillets round the bearing seat |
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
