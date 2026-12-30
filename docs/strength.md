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
| P01 Tower | belt tension and 5 A, both motors | 1.9 | 6 | 1.2 | 3 | 0.19 | -9 % / -12 % |
| P01 Tower | hand, 20 N forward at the tip, arm up | 1.1 | 15 | 0.5 | 7.5 | 0.05 | very low stress |
| P01 Tower | hand, 20 N to the side at the shoulder | 0.2 | 15 | 0.2 | 7.5 | 0.04 | very low stress |
| P03 Motor cradle | belt tension | 3.2 | 6 | 1.3 | 3 | 0.12 | +17 % / +2 % |
| P03 Motor cradle | belt tension and 5 A | 5.0 | 6 | 2.1 | 3 | 0.18 | +17 % / +2 % |
| P04 Motor pulley | belt tension and 5 A | 0.7 | 6 | 0.6 | 3 | 0.01 | +11 % / +17 % |
| P05 Hollow shaft | belt tension and 5 A | 0.3 | 6 | 0.1 | 3 | 0.01 | very low stress |
| P05 Hollow shaft | hand, 20 N sideways at the tip | 1.6 | 15 | 1.0 | 7.5 | 0.02 | very low stress |
| P06 Inner shaft | belt of motor 2 and 5 A | 1.1 | 6 | 0.3 | 3 | 0.03 | +21 % / +22 % |
| P16 Front pulley | belt tension and 5 A | 1.0 | 6 | 0.4 | 3 | 0.02 | +22 % / +97 % |
| P18 Central bench | belt tension and 5 A | 0.7 | 6 | 0.3 | 3 | 0.08 | very low stress |
| P18 Central bench | somebody pulls the shaft out with 100 N | 8.3 | 15 | 2.7 | 7.5 | 0.87 | +0 % / -3 % |
| P18 Central bench | hand, 20 N forward at the tip, arm up | 2.1 | 15 | 0.8 | 7.5 | 0.26 | very low stress |
| P18 Central bench | hand, 20 N forward at the tip, arm level | 2.0 | 15 | 1.1 | 7.5 | 0.04 | very low stress |
| P19 Rear bench | belt tension and 5 A | 1.0 | 6 | 0.5 | 3 | 0.04 | -4 % / -5 % |
| P19 Rear bench | somebody pulls the shaft out with 100 N | 11.6 | 15 | 4.3 | 7.5 | 0.72 | +0 % / +11 % |
| P08 Lid of link 1, alone | belt tension; four screws, and the rim leans on the case | 0.9 | 6 | 0.5 | 3 | 0.02 | +16 % / +23 % |
| P07 Link 1, case alone | belt tension | 0.5 | 6 | 0.2 | 3 | 0.28 | very low stress |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, arm straight | 8.3 | 15 | 3.0 | 7.5 | 4.06 | +6 % / +2 % |
| P07 Link 1, case alone | hand, 20 N sideways at the tip, elbow at 90 degrees | 9.5 | 15 | 5.0 | 7.5 | 4.49 | +1 % / -4 % |
| P07 Link 1, case alone | hand, 20 N in the plane of the arm | 2.9 | 15 | 1.5 | 7.5 | 0.96 | -1 % / +27 % |
| P07 + P08 Link 1, case and lid as one piece | belt tension | 0.9 | 6 | 0.4 | 3 | 0.04 | very low stress |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, arm straight | 3.8 | 15 | 2.7 | 7.5 | 2.04 | +3 % / +2 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N sideways at the tip, elbow at 90 degrees | 5.8 | 15 | 3.8 | 7.5 | 1.21 | +3 % / +30 % |
| P07 + P08 Link 1, case and lid as one piece | hand, 20 N in the plane of the arm | 2.0 | 15 | 0.9 | 7.5 | 0.24 | very low stress |
| P09 Link 2 | hand, 20 N sideways at the tip | 11.6 | 15 | 3.7 | 7.5 | 2.97 | -1 % / +6 % |
| P09 Link 2 | hand, 20 N across the tip in the plane | 2.6 | 15 | 0.4 | 7.5 | 0.29 | +4 % / +30 % |
| P09 Link 2 | belt tension and 5 A, link blocked at the tip | 0.5 | 6 | 0.1 | 3 | 0.06 | very low stress |
| P10 Base housing | hand, 20 N forward at the tip, arm up | 8.5 | 15 | 3.2 | 7.5 | 1.34 | -1 % / +8 % |
| P10 Base housing | stop button pressed with 60 N | 4.9 | 15 | 2.0 | 7.5 | 0.64 | +12 % / +4 % |
| P11 Base floor | hand, 20 N forward at the tip, arm up | 9.8 | 15 | 3.9 | 7.5 | 1.69 | -3 % / +97 % |
| P11 Base floor | hand, 20 N backward at the tip, arm up | 7.9 | 15 | 4.9 | 7.5 | 1.51 | +2 % / +3 % |
| P11 Base floor | hand, 20 N to the right at the tip, arm up | 8.0 | 15 | 4.5 | 7.5 | 1.11 | +7 % / +22 % |
| P11 Base floor | hand, 20 N to the left at the tip, arm up | 9.0 | 15 | 3.6 | 7.5 | 1.60 | -1 % / +82 % |
| P11 Base floor | standing | 4.9 | 6 | 1.1 | 3 | 0.28 | -4 % / -10 % |
| P11 Base floor | tipping forwards, all weight on the front feet | 8.0 | 15 | 1.8 | 7.5 | 0.23 | -4 % / +26 % |
| P11 Base floor | tipping backwards, all weight on the rear feet | 11.8 | 15 | 2.7 | 7.5 | 0.72 | +1 % / -13 % |
| P14 Foot on the rail | standing | 0.3 | 6 | 0.2 | 3 | 0.04 | very low stress |
| P14 Foot on the rail | tipping, half of the weight on one foot | 0.5 | 15 | 0.3 | 7.5 | 0.06 | very low stress |
| P14 Foot on the rail | a push of 100 N down on one foot | 2.0 | 15 | 1.2 | 7.5 | 0.27 | +6 % / +126 % |
| P23 Crosspiece of the rails | standing, without the help of the floor | 4.6 | 6 | 1.9 | 3 | 0.89 | +17 % / +35 % |
| P23 Crosspiece of the rails | tipping, all weight on the feet of one rail | 7.7 | 15 | 3.1 | 7.5 | 1.48 | +17 % / +35 % |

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
