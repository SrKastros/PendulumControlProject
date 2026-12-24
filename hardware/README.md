# Pendulum hardware

A single pendulum mounted straight on the motor shaft, with an AS5048A magnetic
encoder behind the motor. Every size, mass and simulator value comes from one
file, [`parameters.yaml`](parameters.yaml), which gives each number its unit,
source and confidence.

The motor is an ODrive D5065 270KV or a 5065 clone. Clones differ, so measure
yours. The direct-drive mechanism is an assumption until it is confirmed.

## How it goes together

The frame clamps to a table with its front face level with the table edge, so
the 250 mm arm swings in front of the edge and can turn full circles. The motor
sits inside the frame, which covers the spinning can.

- **Print** (PETG): `frame` on its front face, `encoder_plate`, `carrier`,
  `collar_lower`, `collar_upper`, `magnet_holder`. Print the last four solid,
  because the masses assume it.
- **Cut**: aluminium tube, 10 x 1 mm, 275 mm long, with four 3.2 mm cross holes.
- **Buy**: motor, 8 mm flange coupling, 8 M10 wide washers (DIN 9021), a 6 x 2.5 mm
  diametric magnet, AS5048A board, four M3 heat-set inserts, two M3 x 6 set
  screws, and M3 and M4 screws and nuts.

[`generated/parts.md`](generated/parts.md) lists every part with its mass.

## Measure before you print or build

These values are guesses or come from a similar motor. Correct them in
`parameters.yaml`, then generate again.

| Measure | Assumed | Why it matters |
|---|---|---|
| Motor bolt circle | 28.3 mm (slots take 24 to 33) | The motor may not bolt on |
| Front and rear shaft length | 20 mm and 12 mm | Coupling grip, magnet gap |
| Depth of the motor's M4 threads | 4 mm of screw goes in | A long screw can damage the windings |
| Flange coupling sizes | 12 mm long, 31 mm flange | Carrier bolts |
| AS5048A board holes | 2.5 mm from the edges | Holder slots |
| Friction and rotor inertia | see the sheet | Controller tuning |

## Generate and test

```sh
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m pendulum_cad.generate
python -m pytest tests
```

The Gazebo tests need the Gazebo Harmonic Python bindings (`gz.sim8`) and are
skipped without them. If they belong to another Python, name it in the
`GAZEBO_PYTHON` environment variable.

Run the models:

```sh
python -m mujoco.viewer --mjcf=generated/mujoco/pendulum.xml
GZ_SIM_RESOURCE_PATH=generated/gazebo/models gz sim generated/gazebo/world.sdf
```

## Conventions

- Angle 0 hangs down. Positive is counter-clockwise seen from the front, which is
  a right-handed turn about +X, the motor axis pointing out of the front.
- `generated/plant_parameters.json` is in SI units, for the controller code.
- In both simulators the rotor's inertia is included in the arm link. The JSON
  gives it separately as well.
- The simulators have no contacts, and no cogging torque.

## Safety

Nothing here has been built or tested on a motor. Have someone qualified check it
before you use it.

- The motor can reach about 6500 rpm at 24 V. Set the ODrive's current and
  velocity limits and an emergency stop before fitting the arm.
- The weight passes about 7 mm in front of the table edge, which can trap
  fingers. Put a screen around the arm's 250 mm circle, and stay out of its plane.
- By hand estimate, the bolt bearing on the printed collar reaches the plastic's
  strength at roughly 160 rad/s. The 22 rad/s limit is well below that, but a
  runaway motor is not.
- Nothing detects a magnet that slips slowly. Lock the magnet holder with its two
  M3 x 6 set screws and threadlocker, then paint a line along its groove and on to
  the shaft. Check the line through the slot on top of the frame before each run.
