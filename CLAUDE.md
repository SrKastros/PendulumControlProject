# Pendulum Control

C++20 model, controllers, safety layer and operator screen for a double pendulum, and a Python package
that trains policies in MuJoCo and Isaac Lab. Two motors in the
tower drive both joints through belts, so both links turn without end. The structure is 3D printed
and all electronics sit in the base. Start with `README.md` and
`docs/architecture.md`; open work is in `docs/assumptions.md`. `docs/simulation.md` explains the simulators and the training, `docs/ros2.md` ROS 2, `docs/xdrive.md` the motor drive.

- **Never move a real motor** without a yes from the person beside it: no `--backend odrive`, and no
  `odrivetool` command that turns the motor on.
- Nothing has been built and nothing has run on hardware. Do not write otherwise until it has.
- Every algorithm sends a `JointCommand`, reports one `RobotState`, and every backend goes through `CanDrive` and the messages of the
  ODrive. What exists twice, in C++ and in `python/pendulum_lab`, has a test in `python/tests` that compares both.
- `curso` teaches control in Spanish, one folder per lesson. `python/tests/test_course.py` checks what the lessons
  say. After a change to a controller, the model or a policy, run its demos again and correct the numbers.
- Use the project skills: `pendulum-cpp-repo` for code, `pendulum-model-and-control` for maths and
  tuning, `pendulum-rig-hardware` for the rig, `pendulum-printed-structure` for printed parts and
  their strength, `pendulum-parts-sourcing` for the parts list, `pendulum-build-guide` for the build
  instructions.
- Skills listed in `.claude/skills/THIRD_PARTY.md` are unmodified copies. Do not edit or format them.
- Sizes live in `hardware/cad/params.py`. Everything in `hardware/generated`,
  `hardware/analysis/results` and `hardware/electrical/cables.csv` is generated: see
  `hardware/README.md`.

Build and test:

```sh
cmake -S . -B build -G Ninja && cmake --build build && ctest --test-dir build --output-on-failure
pip install -e 'python[mujoco,test]' && (cd python && ruff check . && python -m pytest -q)
```
