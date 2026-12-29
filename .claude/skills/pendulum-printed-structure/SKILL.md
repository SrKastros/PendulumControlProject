---
name: pendulum-printed-structure
description: Check that the pendulum's parts are strong and stiff enough, above all the 3D-printed ones, and correct those that are not. Use for load cases, stress analysis, finite elements, print orientation, inserts, fatigue and creep of the links, housings, clamps and base.
---

# Strength of the printed pendulum

Use `quick-fea` for the solver, `machine-element-sizing` for screws, shafts and bearings, `agentscad-fdm-dfam` and `3d-printing` for printing. This skill says what to load, what to allow and when to stop.

In this repository the studies are in `hardware/analysis`: `massprops.py`, `calc.py`, `stress.py` and `report.py`, which writes `docs/strength.md`. Run them as `hardware/README.md` shows, and extend them instead of starting new ones.

## 1. Loads first

Take masses, lengths and inertias from the design files, never from memory. List these cases, each with its numbers:

| Case | Load |
| --- | --- |
| Normal move | speed limit and torque limit of the software |
| Runaway | speed trip with peak drive torque |
| Fall | highest speed after losing power upright, from energy, without friction |
| Drive | belt tension on both spans plus the working pull; peak torque at a blocked link |
| Hand | a person pulls the tip or lifts by the arm; state the force you assume |
| Hit | the arm meets something at the trip speed, see below |
| Base | weight, the reaction to the arm, and lifting by the handles |

The first three come from the motion of both links together:

```sh
python3 .claude/skills/pendulum-printed-structure/scripts/joint_loads.py --help
```

It gives the largest force at each joint over all angles. Then:

- Bending in a link and its clamp is force times distance. Add the twist and side bending from the gap between the planes of the links: the forces do not pass through the clamp.
- Belt tension often exceeds the motion loads, and it never goes away. Check it for creep.
- For a hit, `F = sqrt(2 E k)`, with `E` the energy of both links and `k` the stiffness from the study. If no printed part can take it, say which part breaks first and where the pieces go. The robot has no screen, so people keep their distance.

## 2. What a print can take

Printed parts are weaker across the layers. Two published examples for PETG, solid prints:

| Source | Along the layers | Across | Ratio |
| --- | --- | --- | --- |
| [Amza 2021](https://pmc.ncbi.nlm.nih.gov/articles/PMC7918060), low-cost printer | 31 MPa | 15 MPa | 0.49 |
| [Polymaker PolyMax PETG](https://polymaker.com/wp-content/uploads/TDS_Polymaker_PolyMax-PETG_V5.5_2026-01-06_EN.pdf) | 38 MPa | 29 MPa | 0.78 |

Until coupons from the real printer and spool are broken, use 30 MPa along and 15 MPa across, with a modulus of 1600 MPa. Divide by these factors, which are choices of this project and not published values:

| Load | Safety factor on strength |
| --- | --- |
| Rare and short: fall, hand, hit | 2 |
| Repeated: normal moves, runaway | 5, because fatigue data for printed PETG was not found |
| Constant: belt tension, clamps, press fits | 5, because plastic keeps creeping |

- Judge the largest tension across the layers against the lower strength. Von Mises stress alone hides it.
- Sparse infill is not solid. Model the walls, or make loaded zones solid with more walls.
- Compare the temperature near motors and the brake resistor with the glass transition, about 80 °C for PETG and 60 °C for PLA. Do not use PLA beside a motor.

## 3. Study

1. Estimate by hand first, then solve. Explain any difference above 15 %.
2. Hold and load the real contact areas: the washer ring under a screw, half the bearing seat. Not the whole hole.
3. Halve the mesh. Accept when displacement changes less than 2 % and the stress at the critical place less than 5 %.
4. **Use the peak at real holes and fillets, not the 99th percentile** that `quick-fea` suggests for its margin. On a plate with a hole the percentile gave 8.3 MPa where the true peak was 16. Leave out a peak only at a perfectly sharp corner that has no fillet in the model, and then add the fillet.
5. Check stiffness too: sag at the tip, belt centre distance under tension, and the first natural frequency against the control bandwidth.
6. Screws: check insert pull-out, bearing pressure in the plastic, and preload lost by creep. Add washers or metal sleeves on constant loads. Test inserts in a coupon.
7. Shafts: a print that stands on its end breaks across its layers, and stress falls with the cube of the diameter. Here 8 mm would see 44 MPa and at least 14.4 mm is needed. Print pulley and shaft, or pulley and link, as one part. Put a steel screw through the middle, carry torque by shape, and hold each shaft with a shoulder at one side and a screwed part at the other. Never let a printed clamp or bore hold a shaft by friction: creep loosens it, and the encoders on the motors do not see the slip.

`quick-fea` is linear, isotropic and has no contact. It says nothing about fatigue, creep or impact.

## 4. If a part fails

Try in this order, and repeat the study after each change: turn the print so the load runs along the layers; add a fillet; add height in the bending direction; add walls; pass a screw or tube through the weak layers; buy a metal or carbon part. Check mass, inertia and motor margin again, because a heavier arm raises every load.

Fewer printed parts is a goal, but split a part when one piece would put a main load across the layers.

## 5. Report

One row per part: case, load, material, print direction, hand result, solver result, mesh change, allowed stress, safety factor, pass or fail, and the correction made. Name the parts not checked. Until coupons are broken and the arm is tested with weights, write "calculated", never "proven".
