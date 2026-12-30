# Handoff

30 December 2026, version 4.0.0, revision L in the drawings: the only design in this repository.

- **Base:** all electronics inside. It stands on two rails with printed feet, joined to an H by a printed crosspiece.
- **Shafts:** printed. A hollow one of 35 mm, an inner one of 15 mm with a steel M5 through it, and a post of 25 mm at the elbow on which
  link 2 turns like a wheel. Each has two bearings, a shoulder at one side, a screwed stop at the other and an O-ring between.
- **Pulleys:** each turns round its own bearing, held by a bench inside the tower or by the lid of link 1.
- **Air between moving parts:** at least 1.4 mm, 0.7 mm beside bearings.
- **Acceleration limit:** 18 rad/s². With 20 the controllers failed the test with 20 % more mass.
- **Electronics:** drawn from published models or data sheets in `hardware/cad/boards.py`. The Raspberry Pi is a 3 B.

**Goal:** build a small double pendulum robot whose two joints turn without end under control. **Next action:** order
the parts, measure them as step 1 of [build.md](build.md) says, and print the test piece.

## State

| Part | State | See it with |
| --- | --- | --- |
| Model, observer, five controllers | Work in simulation | `./build/pendulum_sim --controller all` |
| Training package | Trained the policy in `config` with MuJoCo. Isaac Lab ran without a GPU for a short test only | `pendulum-lab evaluate` |
| MuJoCo, Isaac Lab and Gazebo as the robot | The whole control program drives the tour in each | `tools/check_link.sh`, see [simulation.md](simulation.md) |
| Operator screen, safety layer | Work on the simulated robot | `./build/pendulum_rig` |
| Faults | Every tested fault turns the motors off, except the gaps listed in [safety.md](safety.md) | `./build/tests/fault_injection` |
| MuJoCo comparison | Within 0.2° of the C++ model | `./build/pendulum_mujoco` |
| Mechanism | Designed with bought parts, checked in 3D, **not built** | [hardware/README.md](../hardware/README.md) |
| Strength | Calculated, **not tested** | [strength.md](strength.md) |
| Wiring | Checked against the software, **not built** | `python3 -m unittest discover -s hardware/electrical` |
| ODrive driver | Runs in every simulation, **never connected to a board** | |

## Rejected

| Idea | Reason |
| --- | --- |
| Slip ring or encoder at the elbow | Costs more, and every contact can fail. The second belt drive turns link 2 from the tower |
| Motors straight on the joints | A second motor on link 1 needs wires through the shoulder and makes the arm heavy |
| Machined parts, carbon tubes | Cost and waiting time. The printed parts stay below their limits, see [strength.md](strength.md) |
| Open 24 V supply inside the base | Mains wiring by hand. The closed supply costs little more |
| Hall sensor or index mark at each joint | The operator hangs the links straight instead. The motor then has four possible places, 24° apart, and the nearest is right |
| Clamps on the table, a wooden board | The owner wanted neither. The robot stands on printed feet at the ends of its rails, and tips over with 9.3 N at the raised tip |
| A printed shaft of 8 mm | 44 MPa across its layers when somebody pushes the tip with 20 N, against 7.5 allowed. It needs 14.4 mm at least |
| Printed clamps, metal hubs, set screws | Fragile or more complicated. Pulley and shaft are one printed part, so most of these joints are gone |
| Rear bearing in the rear cover, or a cover split in two | The cover would have to come off to reach the belts, and the shafts would lose their support. Both benches stay when it is open |
| Thrust bearings clamped at both sides | Another builder reports a lot of friction. A soft O-ring takes the play up instead |
| Bought steel shafts | They worked in the calculation, but the owner wants printed ones, and they need hubs and pulleys with set screws |
| Flashing firmware 0.5.6 | Clones can hang at the start. The program works with 0.5.1 |

## Open

- The bell holes, the depth of the threads and the length of the motor come from a seller's drawing.
- The clone of the ODrive has no published outline. The holes come from pictures and the original.
- Friction, the torque constant and the current that the motors stand are estimates.
- Loop timing was never measured on a Raspberry Pi.
- The simulated ODrive was written from the firmware source. Compare it with the board in stage 3 of the bring-up.
- Speed and position commands are locked on the real robot until somebody tunes the loops inside the drive.
- The policy of `rl` was trained around estimated values. Measure friction, masses and torque constant, set them in the model and train again before it moves a motor.
- Training on a GPU, PhysX and the window of Gazebo were not tried.
- Nothing protects people but distance and glasses. An enclosure would be the next safety step.
- The outline of the encoder board was scaled from a photo with one printed size on it. Its chip side was not seen.
- Feet, rubber and printed shafts were calculated, not tried. The friction of the feet is an estimate.
- The repository has no licence, so others may not reuse it. Its owner has to choose one.
