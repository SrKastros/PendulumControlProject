# Pendulum Control

C++20 model, controllers, safety layer and operator screen for a double pendulum with one
direct-drive motor on the shoulder and a free elbow. Start with
`README.md`, `docs/architecture.md` and `docs/HANDOFF.md`.

- **Never move a real motor** without a yes from the person beside it: no `--backend odrive`, and no
  `odrivetool` command that turns the motor on.
- Nothing has run on hardware. Do not write otherwise until it has.
- Use the project skills: `pendulum-cpp-repo` for code, `pendulum-model-and-control` for maths and
  tuning, `pendulum-rig-hardware` for the rig.
- Skills listed in `.claude/skills/THIRD_PARTY.md` are unmodified copies. Do not edit or format them.

Build and test:

```sh
cmake -S . -B build -G Ninja && cmake --build build && ctest --test-dir build --output-on-failure
```
