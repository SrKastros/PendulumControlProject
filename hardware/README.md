# Hardware

The printed parts, the bought parts, the wiring and the calculations of the robot. To build it, read
[docs/build.md](../docs/build.md). This page is for changing it.

![The robot from behind, without its rear cover](../docs/media/build/rear.jpg)

| What | File |
| --- | --- |
| Files to print, already on their right side | [`print/`](print), with sizes in [`printed_parts.csv`](printed_parts.csv) |
| The same parts to open in CAD | [`step/`](step) |
| Parts to buy, with links and what is unconfirmed | [`parts.csv`](parts.csv) |
| Sizes of everything | [`cad/params.py`](cad/params.py) |
| Shapes, one function per part | [`cad/parts.py`](cad/parts.py) |
| Electronic parts with their sockets | [`cad/boards.py`](cad/boards.py) |
| The robot: every body, screw and cable in its place | [`cad/assembly.py`](cad/assembly.py) |
| Wires and cables | [`electrical/`](electrical) |
| Loads, stresses, screws | [`analysis/results/`](analysis/results) |
| Masses for the controllers, models for MuJoCo, Gazebo and Isaac Lab | [`generated/`](generated) |

Published models of bought parts, with their sources, are in [`cad/vendor`](cad/vendor). The others are drawn from their dimensions.

| | Link 1 | Link 2 |
| --- | --- | --- |
| Length | 139.7 mm, shoulder to elbow | 110 mm, elbow to tip |
| Mass with its shafts, pulleys and bearings | 248 g | 64 g |
| Centre of mass from its joint | 47.4 mm | 15.7 mm |

Holding link 1 level takes 0.203 N·m in the model, against a configured limit of 0.40 N·m.
See the [digital audit in Spanish](../docs/es/auditoria-fisica.md) for margins, unresolved
protection, CAD exclusions and the tests that need physical evidence.

## Change something

1. Edit `cad/params.py`, or a part in `cad/parts.py`.
2. Install the tools once. They need Python 3.12 or newer:

   ```sh
   python -m venv .venv && . .venv/bin/activate
   pip install -r requirements.txt
   ```

3. Generate and check again, from this folder:

   | Step | Command | Time |
   | --- | --- | --- |
   | Do any two bodies overlap? | `python cad/check_static.py 0 1` | 5 min |
   | Does anything touch while both links turn? | `python cad/check_motion.py 0 1` | 7 min |
   | How much air is there between moving parts? | `python cad/check_gaps.py 0 1` | 3 min |
   | Does every screw reach, and not too far? | `python cad/check_screws.py` | 1 min |
   | Can every part get to its place? | `python cad/check_assembly.py` | 2 min |
   | Parts list and cables against the model | `python cad/lists.py` | 1 min |
   | Masses | `python analysis/massprops.py` | 1 min |
   | Hand calculations | `python analysis/calc.py` | 1 s |
   | Values for the controllers, models for the simulators | `python analysis/plant.py --meshes --usd` | 1 min |
   | Stresses, one part or all | `python analysis/stress.py P07` | 1 to 5 min a part |
   | Summary of the stresses | `python analysis/report.py` | 1 s |
   | Printable files | `python cad/export.py OUT` | 1 min |
   | Reopen the committed STEP and STL files against the print manifest | `python cad/check_exports.py` | |
   | Check E12 against nearby bodies, fails on the current design | `python cad/check_limiter.py` | |
   | Evaluate the unadopted E12 and W7b layout variant | `python cad/check_limiter.py --study` | |
   | Cross-check calculated dynamics against the control model | `python -m unittest discover -s analysis` | |

   A check prints every problem it finds. `check_static.py K N`, `check_motion.py K N` and `check_gaps.py K N` do only part K of N, so several can
   run side by side.

4. Train both networks again, `./build/train_policy` and `pendulum-lab train --install`, and run the tests of the program.

The pictures of the guide need Blender's Python package, `pip install bpy`:
`python cad/meshdump.py robot.pkl && python cad/pictures.py robot.pkl OUT 0 1`.

**What the checks cannot see:** the slack of real prints, bent parts, cables that lie otherwise than drawn, and any size
that a seller got wrong.

## Why it is built like this

| Rejected | Reason |
| --- | --- |
| Motor or encoder at the elbow | Wires through the shoulder, or a slip ring |
| Printed shaft of 8 mm | 44 MPa across its layers against 7.5 allowed. It needs 14.4 mm at least |
| Metal hubs, set screws, bought steel shafts | More parts that can come loose. Pulley and shaft are one printed part |
| Bearing in the rear cover | The shafts would lose their support when it is open |
| Clamped thrust bearings | Friction. A soft O-ring takes up the play instead |
| Clamps on the table | The owner wanted a robot that stands by itself |

## Conventions

- Millimetres in the CAD files, SI units in `generated`.
- x points out of the front along the joints, y to the right seen from the front, z up. The origin is the shoulder at the
  front face of the tower.
- Both angles are 0 hanging down. Positive is counter-clockwise seen from the front.
- `P` is printed, `B` is bought and mechanical, `E` electronics, `G` table mount, `F` a screw, `W` a cable.
- In the models for the simulators the joints are `shoulder` and `elbow`, and the elbow is measured from link 1. Motor 2 acts on
  their sum.
