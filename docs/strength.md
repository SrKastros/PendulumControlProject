# Does it hold?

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
| P01 Tower | belt tension and 5 A, both motors | 2.2 | 6 | 1.3 | 3 | 0.26 | -4 % / -18 % |
| P01 Tower | hand, 20 N forward at the tip, arm up | 4.4 | 15 | 2.4 | 7.5 | 0.36 | +19 % / +14 % |
| P01 Tower | hand, 20 N to the side at the shoulder | 0.2 | 15 | 0.2 | 7.5 | 0.04 | very low stress |
| P03 Motor cradle | belt tension | 3.2 | 6 | 1.3 | 3 | 0.12 | +17 % / +2 % |
| P03 Motor cradle | belt tension and 5 A | 5.0 | 6 | 2.1 | 3 | 0.18 | +17 % / +2 % |
| P04 Motor pulley | belt tension and 5 A | 0.7 | 6 | 0.6 | 3 | 0.01 | +11 % / +17 % |
| P05 Quill | belt tension and 5 A | 0.3 | 6 | 0.1 | 3 | 0.02 | very low stress |
| P05 Quill | hand, 20 N sideways at the tip | 1.9 | 15 | 1.6 | 7.5 | 0.04 | +7 % / +20 % |
| P06 Pulley of motor 2 | belt tension and 5 A | 0.3 | 6 | 0.1 | 3 | 0.02 | very low stress |
| P07 Link 1, case alone | belt tension | 0.4 | 6 | 0.2 | 3 | 0.01 | very low stress |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, arm straight | 11.2 | 15 | 6.1 | 7.5 | 0.26 | -0 % / +18 % |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, elbow at 90 degrees | 10.6 | 15 | 6.6 | 7.5 | 4.85 | +1 % / +4 % |
| P07 Link 1, case alone | hand, 20 N in the plane of the arm | 0.8 | 15 | 0.2 | 7.5 | 0.31 | very low stress |
| P07 + P08 Link 1, case and lid as one piece | belt tension | 0.4 | 6 | 0.2 | 3 | 0.01 | very low stress |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, arm straight | 10.3 | 15 | 5.4 | 7.5 | 0.26 | +1 % / +20 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, elbow at 90 degrees | 9.4 | 15 | 6.1 | 7.5 | 1.27 | +2 % / +26 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N in the plane of the arm | 0.8 | 15 | 0.4 | 7.5 | 0.18 | very low stress |
| P09 Link 2 | hand, 20 N sideways at the tip | 8.6 | 15 | 4.1 | 7.5 | 1.91 | +21 % / +23 % |
| P09 Link 2 | hand, 20 N across the tip in the plane | 3.1 | 15 | 0.9 | 7.5 | 0.51 | +11 % / +22 % |
| P09 Link 2 | 5 A, link blocked at the tip | 0.6 | 6 | 0.2 | 3 | 0.10 | very low stress |
| P10 Base housing | hand, 20 N forward at the tip, arm up | 8.7 | 15 | 3.6 | 7.5 | 1.33 | +1 % / -1 % |
| P10 Base housing | stop button pressed with 60 N | 4.6 | 15 | 1.9 | 7.5 | 0.65 | +10 % / +10 % |
| P11 Base floor | hand, 20 N forward at the tip, arm up | 9.7 | 15 | 4.0 | 7.5 | 1.70 | -3 % / +92 % |
| P11 Base floor | hand, 20 N backward at the tip, arm up | 9.6 | 15 | 5.9 | 7.5 | 1.56 | +37 % / +36 % |
| P11 Base floor | hand, 20 N to the right at the tip, arm up | 7.8 | 15 | 3.7 | 7.5 | 1.11 | +8 % / -4 % |
| P11 Base floor | hand, 20 N to the left at the tip, arm up | 8.9 | 15 | 3.6 | 7.5 | 1.61 | -2 % / +70 % |
| P06 Pulley of motor 2 | belt tension and 5 A, flats alone | 0.3 | 6 | 0.1 | 3 | 0.02 | very low stress |
| P09 Link 2 | 5 A, link blocked at the tip, flats alone | 0.5 | 6 | 0.1 | 3 | 0.11 | very low stress |
| P11 Base floor | standing | 4.5 | 6 | 1.1 | 3 | 0.26 | +0 % / +30 % |
| P11 Base floor | tipping forwards, all weight on the front feet | 7.5 | 15 | 1.6 | 7.5 | 0.20 | +1 % / +39 % |
| P11 Base floor | tipping backwards, all weight on the rear feet | 10.9 | 15 | 2.8 | 7.5 | 0.68 | +6 % / +30 % |
| P14 Foot on the rail | standing | 0.3 | 6 | 0.2 | 3 | 0.03 | very low stress |
| P14 Foot on the rail | tipping, half of the weight on one foot | 0.4 | 15 | 0.3 | 7.5 | 0.05 | very low stress |
| P14 Foot on the rail | a push of 100 N down on one foot | 2.1 | 15 | 1.3 | 7.5 | 0.27 | +2 % / +139 % |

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
| Without the frame of the old front screen the robot tips over with 4 N at the tip of the raised arm | Two rails of 500 mm across the base, with a printed foot and rubber on each end: 8.5 N to the front, 10.5 N to the back, 16.4 N to the side. That covers its own motion and a bump, not a person who leans on it |
| A fine study of the floor with those loads: 15.3 and 8.6 MPa beside a rear screw post, against limits of 15 and 7.5 | The rim of the floor now runs round the two rear posts, and a fifth screw holds the floor to the rear rail beside the weak one. Fine study: 9.9 and 4.4 |
| The first feet reached 84 mm to the front. Their lever twisted the floor to 10.2 MPa while standing, against 6, and to 16.9 MPa while tipping, against 15 | Feet of 70 mm and four screws instead of two at the front rail: 4.5 and 7.5 MPa |
| Plain shafts held link 2 and the pulley of motor 2 by friction alone, twice the torque after creep | Bought shafts with six flats. With both clamps loose the flats still carry the full torque |
| Nothing but clamps and set screws set where the parts sit along the shafts | The clip on each shaft is a stop. A screw in the end of the elbow shaft holds link 2, and a knob in the rear cover holds the inner shaft |
| The elbow belt had no way to be tightened | Arm 0.3 mm shorter, and an idler with a slot |

## If the arm is stopped at full speed

At 16 rad/s the arm holds 0.52 J. Stopped by a rigid object at the tip, it would push with about 190 N, found from the
stiffness of the arm. That is about ten times the hand load, so **link 2 breaks** close to the elbow shaft. The
supervisor stops the motors, but it cannot take the energy out. So:

- Wear safety glasses, stand behind the robot and keep everybody 2.5 m away at the sides: a piece flies in the plane of
  the arm, and no screen stops it.
- After any crash, throw link 2 away and look at link 1 with a lamp, even if they look intact.

## What to look at

Before each session: white lines or cracks at the elbow end of link 1, at the clamp of link 2 and at the arms of both
motor cradles. Printed PETG gets weaker with time and heat. Replace links 1 and 2 after a year of use or after the first
crash.
