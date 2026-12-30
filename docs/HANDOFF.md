# Handoff

30 December 2026, version 3.9.0, called revision L in the drawings. It stands on two rails with printed feet, joined to an H by a printed
crosspiece, and every part is printed or bought in its final size. Revision L also rebuilt every electronic part from published models or
its data sheet (`hardware/cad/boards.py`): revision K showed a Raspberry Pi 4, and the owner has a 3. Joints, belts and arm are those of revision K. Revision G took shafts with six flats, because the owner feared that plain ones slip. Revision H uses the clips of the shafts as stops, and presses and glues the magnets. Revision I replaces both printed clamps by bought metal hubs, screwed to the shaft and to the printed part, because the owner found the clamps fragile and complicated. Revision J prints the shafts, as the owner asked: a hollow shaft of 35 mm, an inner shaft of 15 mm with a steel M5 through it, and a post of 25 mm at the elbow on which link 2 turns like a wheel. Each has two bearings, a shoulder at one side, a screwed part at the other and an O-ring between. Revision K supports every pulley, because the owner saw in revision J that belts pulled beside the bearings and that parts ran too close: two benches inside the tower and the lid of link 1 carry a bearing inside each pulley, the hollow shaft has a screwed stop ring, the inner shaft a stop cap with washer and lock nut, and moving parts have at least 1.4 mm of air, 0.7 mm beside bearings. With the weight of the elbow hub in revision I the controllers failed the test with 20 % more mass, so links 1 and 2 lost some plastic and the acceleration limit went from 20 to 18 rad/s². Revision D had two C-clamps and a pocket for an encoder
board of 15 x 17 mm. The owner's photo showed a disc of 17 mm with flat sides 14 mm apart, and the owner did not want clamps:
revision E got a pocket for that disc and a wooden board, which the owner did not want either. Revision C had a clear sheet in front and glued magnets. Version 2 was a one-motor rig with carbon tubes, and
version 1 a single pendulum. Both are in the git history.

**Goal:** build a small double pendulum robot whose two joints turn without end under control. **Next action:** order
the parts, measure them as step 1 of [build.md](build.md) says, and print the test piece.

## State

| Part | State | See it with |
| --- | --- | --- |
| Model, observer, three controllers | Work in simulation | `./build/pendulum_sim --controller all` |
| Operator screen, safety layer | Work on the simulated robot | `./build/pendulum_rig` |
| Faults | Every tested fault turns the motors off, except the gaps listed in [safety.md](safety.md) | `./build/tests/fault_injection` |
| MuJoCo comparison | Within 0.2° of the C++ model | `./build/pendulum_mujoco` |
| Mechanism | Designed with bought parts, checked in 3D, **not built** | [hardware/README.md](../hardware/README.md) |
| Strength | Calculated, **not tested** | [strength.md](strength.md) |
| Wiring | Checked against the software, **not built** | `python3 -m unittest discover -s hardware/electrical` |
| ODrive drivers | Compiled, messages tested, **never connected** | |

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
| Printed clamps, metal hubs, set screws | Revisions H and I. Pulley and shaft are now one printed part, so most of these joints are gone |
| Rear bearing in the rear cover, or a cover split in two | The cover would have to come off to reach the belts, and the shafts would lose their support. Both benches stay when it is open |
| Thrust bearings clamped at both sides | Another builder reports a lot of friction. A soft O-ring takes the play up instead |
| Bought steel shafts | They worked in the calculation, but the owner wants printed ones, and they need hubs and pulleys with set screws |
| Flashing firmware 0.5.6 | Clones can hang at the start. The program works with 0.5.1 |

## Open

- The bell holes, the depth of the threads and the length of the motor come from a seller's drawing.
- The clone of the ODrive has no published outline. The holes come from pictures and the original.
- Friction, the torque constant and the current that the motors stand are estimates.
- Loop timing was never measured on a Raspberry Pi.
- Nothing protects people but distance and glasses. An enclosure would be the next safety step.
- The outline of the encoder board was scaled from a photo with one printed size on it. Its chip side was not seen.
- Feet, rubber and printed shafts were calculated, not tried. The friction of the feet is an estimate.
- The repository has no licence, so others may not reuse it. Its owner has to choose one.
