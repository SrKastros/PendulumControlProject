# Handoff

24 December 2026, version 1.0.0.

**Goal:** balance the real arm. **Next action:** check the motor and the board against the first two
tables of [assumptions.md](assumptions.md), then print the parts.

## State

| Part | State | See it with |
| --- | --- | --- |
| Model, four controllers | Work in simulation | `./build/pendulum_sim --controller all --start 180` |
| Operator screen, safety layer | Work on the simulated rig | `./build/pendulum_rig` |
| Faults | Every tested fault turns the motor off, except the known gaps in [safety.md](safety.md) | `./build/tests/fault_injection` |
| MuJoCo comparison | Within 1.1 degrees of the C++ model | `./build/pendulum_mujoco` |
| Gazebo model | Passes its tests with Gazebo Harmonic installed | `cd hardware && python -m pytest tests` |
| ODrive and encoder drivers | Compiled, messages tested, **never connected** | |
| Mechanism | Designed, **not printed** | `hardware/generated/print` |
| Double pendulum | Model and MPC test only, no mechanism | |

## Rig

- Motor ReadyToSky 5010 360 KV, ODrive 3.6 clone. Neither was at hand, so nothing has been measured.
- `config/drive.json` has no encoder zero, so the program refuses to use the real motor. This is
  intended. Stage 4 of [bring-up.md](bring-up.md) finds the zero.

## Rejected

- **Flashing firmware 0.5.6:** clones can hang at the start. The program works with 0.5.1.
- **A gearbox or a heavier arm:** the motor holds this arm level with 72% of its limit.
- **Reading the encoder on the Pi only:** the ODrive needs it to turn the motor.

## Open

- A slowly creeping magnet is not detected with one encoder. A second one on the arm solves it. The
  software supports it, the 3D model has no mount for it.
- Loop timing was never measured on a Raspberry Pi.
- The repository has no licence, so others may not reuse it. Its owner has to choose one.
