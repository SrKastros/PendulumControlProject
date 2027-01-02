# Does it hold?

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
| P01 Tower | belt tension and 5 A, both motors | 1.9 | 6 | 1.2 | 3 | 0.19 | -9 % / -12 % |
| P01 Tower | hand, 20 N forward at the tip, arm up | 1.1 | 15 | 0.5 | 7.5 | 0.05 | very low stress |
| P01 Tower | hand, 20 N to the side at the shoulder | 0.2 | 15 | 0.2 | 7.5 | 0.04 | very low stress |
| P03 Motor cradle | belt tension | 3.0 | 6 | 1.3 | 3 | 0.12 | +6 % / +7 % |
| P03 Motor cradle | belt tension and 5 A | 4.7 | 6 | 2.1 | 3 | 0.18 | +6 % / +7 % |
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
| P11 Base floor | hand, 20 N forward at the tip, arm up | 10.0 | 15 | 4.3 | 7.5 | 1.68 | +4 % / +123 % |
| P11 Base floor | hand, 20 N backward at the tip, arm up | 8.3 | 15 | 5.9 | 7.5 | 1.52 | +9 % / +27 % |
| P11 Base floor | hand, 20 N to the right at the tip, arm up | 8.1 | 15 | 4.6 | 7.5 | 1.13 | +1 % / +41 % |
| P11 Base floor | hand, 20 N to the left at the tip, arm up | 9.2 | 15 | 3.9 | 7.5 | 1.59 | +2 % / +94 % |
| P11 Base floor | standing | 4.9 | 6 | 1.1 | 3 | 0.28 | -4 % / -10 % |
| P11 Base floor | tipping forwards, all weight on the front feet | 8.0 | 15 | 1.8 | 7.5 | 0.23 | -4 % / +26 % |
| P11 Base floor | tipping backwards, all weight on the rear feet | 11.8 | 15 | 2.7 | 7.5 | 0.72 | +1 % / -13 % |
| P14 Foot on the rail | standing | 0.3 | 6 | 0.2 | 3 | 0.04 | very low stress |
| P14 Foot on the rail | tipping, half of the weight on one foot | 0.5 | 15 | 0.3 | 7.5 | 0.06 | very low stress |
| P14 Foot on the rail | a push of 100 N down on one foot | 2.0 | 15 | 1.2 | 7.5 | 0.27 | +6 % / +126 % |
| P23 Crosspiece of the rails | standing, without the help of the floor | 4.6 | 6 | 1.9 | 3 | 0.89 | +17 % / +35 % |
| P23 Crosspiece of the rails | tipping, all weight on the feet of one rail | 7.7 | 15 | 3.1 | 7.5 | 1.48 | +17 % / +35 % |

"Hand" is a person who pulls the tip of link 2 with 20 N. "5 A" is the full current of a motor against a blocked link. A change above about
20 % means that the number is a guide, not a result. The case of link 1 alone is the worst case, as if its lid did not help at all.

Written by `hardware/analysis/report.py`.
