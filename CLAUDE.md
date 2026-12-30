# Pendulum Control

C++20 model, controllers, safety layer and operator screen for a double pendulum. Two motors in the
tower drive both joints through belts, so both links turn without end. The structure is 3D printed
and all electronics sit in the base. Start with `README.md`, `docs/architecture.md` and
`docs/HANDOFF.md`.

- **Never move a real motor** without a yes from the person beside it: no `--backend odrive`, and no
  `odrivetool` command that turns the motor on.
- Nothing has been built and nothing has run on hardware. Do not write otherwise until it has.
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
```
