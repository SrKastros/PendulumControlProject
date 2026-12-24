# Handoff

24 December 2026, version 2.1.0. Version 1 was a single pendulum; it is in the git history.

**Goal:** balance the real double pendulum. **Next action:** check the motor and the board against the first two
tables of [assumptions.md](assumptions.md), then order from the
[parts list](../hardware/parts.csv) and print the parts.

## State

| Part | State | See it with |
| --- | --- | --- |
| Model, observer, swing-up, three controllers | Work in simulation | `./build/pendulum_sim --controller all` |
| Operator screen, safety layer | Work on the simulated rig | `./build/pendulum_rig` |
| Faults | Every tested fault turns the motor off, except the known gaps in [safety.md](safety.md) | `./build/tests/fault_injection` |
| MuJoCo comparison | Within about 3 degrees of the C++ model | `./build/pendulum_mujoco` |
| Gazebo model | Passes its tests with Gazebo Harmonic installed | `cd hardware && python -m pytest tests` |
| ODrive and encoder drivers | Compiled, messages tested, **never connected** | |
| Mechanism and electronics box | Designed with real parts, **not built** | [hardware/README.md](../hardware/README.md) |
| Wiring | Designed and checked against the software, **not built** | `python3 -m unittest discover -s hardware/electrical` |

## Rig

- Motor 5010, 360 KV (ReadyToSky or NEM), ODrive 3.6 clone. Neither was at hand, so nothing has been measured.
- `config/drive.json` has no encoder zeros, so the program refuses to use the real motor. This is
  intended. Stage 4 of [bring-up.md](bring-up.md) finds them.

## Rejected

- **Flashing firmware 0.5.6:** clones can hang at the start. The program works with 0.5.1.
- **Heavier links:** the motor barely holds these level, and swing-up and balance need the reserve.
- **An energy rule for the swing-up:** it brings one link up, not both at the same time.
- **A second MPC for the swing-up:** the plan with stored gains needs almost no computing time.
- **Reading the shoulder encoder on the Pi only:** the ODrive needs it to turn the motor.

## Open

- **The plug that protects the shoulder cable is untested.** Test it first, see
  [safety.md](safety.md).
- Loop timing was never measured on a Raspberry Pi.
- The repository has no licence, so others may not reuse it. Its owner has to choose one.
