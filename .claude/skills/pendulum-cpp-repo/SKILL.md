---
name: pendulum-cpp-repo
description: Change, test, document or audit the C++ code, the operator screen, the CI or the README of this pendulum repository.
---

# Pendulum C++ repository

Read `docs/architecture.md` first. It has the folders, the control cycle and where each number lives.

## Rules that must hold

- The same `ControlLoop`, controllers and supervisor run on the simulated and the real rig. Never add a branch on "real" above the `Backend`.
- `SafetySupervisor` decides every torque. `MotorDrive::send()` is called with its decision, or with a stop. Nothing else may transmit on CAN: on firmware 0.5.1 even a request feeds the drive's watchdog.
- No allocation, lock, file or network access in the control loop. Pass data out through `RingBuffer`.
- SI units, zero hanging down, counter-clockwise positive. Convert only in the driver.
- The shoulder angle keeps its full turns, because the cable winds up. Never wrap it in the supervisor or a controller.
- `hardware/parameters.yaml` is the only source of sizes and motor data. Never edit files in `hardware/generated`.
- Never use `-ffast-math`: it breaks the checks for NaN.
- The operator screen shows state, faults and limits in words, never by colour alone. Stop always works and asks nothing.

## After a change

| Changed | Also do |
| --- | --- |
| Supervisor or driver | Add a case to `tests/fault_injection.cpp`. Remove the check and see that the case fails. Update the table in `docs/safety.md` |
| `hardware/parameters.yaml` | `python -m pendulum_cad.generate`, `./build/plan_swing_up`, `./build/train_policy`, then the MuJoCo comparison |
| Controller tuning | `./build/pendulum_sim --controller all`, with and without `--elbow-zero 1`, and update the README table |
| Public header | Build the `docs` target. Undocumented items fail it. Give units as `[N m]` |
| Operator screen | Look at it in a browser, light and dark, wide and narrow |

## Checks

```sh
cmake -S . -B build -G Ninja -DPENDULUM_WARNINGS_AS_ERRORS=ON -DPENDULUM_BUILD_DOCS=ON
cmake --build build && ctest --test-dir build --output-on-failure -j 4
cmake --build build --target docs
git ls-files '*.cpp' '*.hpp' ':!.claude' | xargs clang-format-18 --dry-run --Werror
```

`.github/workflows/ci.yml` also runs sanitizers, `clang-tidy`, 64-bit Arm, the 3D model and MuJoCo.

## Audit order

1. Can any path reach the motor without the supervisor?
2. Units, signs and frames at each boundary.
3. Allocation, locks, exceptions or logging in the loop.
4. Data races between loop, telemetry and server. Build with `-fsanitize=thread` and use the screen.
5. Agreement between CAD, configuration, simulators and `docs/model.md`.
6. Tests that would still pass if the code were wrong. Break a sign and see that a test fails.

Say what was run and what was only read. Never call something proven on hardware from simulation.
