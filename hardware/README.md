# Pendulum hardware

A single pendulum mounted straight on the motor shaft, with an AS5048A magnetic
encoder behind the motor. Every size, mass and simulator value comes from one
file, [`parameters.yaml`](parameters.yaml), which gives each number its unit,
source and confidence.

The motor is a ReadyToSky 5010, 360 KV. No drawing of it was found, so some sizes
are assumed. They are listed below and can be changed in the sheet.

## How it goes together

The frame clamps to a table with its front face level with the table edge, so
the 250 mm arm swings in front of the edge and can turn full circles. The motor
bolts to a plate inside the frame, which surrounds most of the spinning bell. The
arm clamps to the bell with the motor's own propeller adapter. This motor has no
rear shaft, so the encoder magnet is glued to the end of the main shaft and turns
inside a hole in the motor plate.

- **Print** (PETG): `frame` on its front face, `encoder_plate`, `carrier`,
  `collar_lower`, `collar_upper`, `magnet_holder`, and the tool
  `magnet_jig_tool`. Print the carrier, collars and holder solid, because the
  masses assume it.
- **Cut**: aluminium tube, 10 x 1 mm, 238 mm long, with four 3.2 mm cross holes.
- **Buy**: motor with its propeller adapter and a locking nut, 3 plain M10 washers
  (DIN 125), a 6 x 2.5 mm diametric magnet, AS5048A board, four M3 heat-set
  inserts, four M3 x 8 and four M3 x 20 screws, M3 nuts, and epoxy.

Fit the motor first. Then push the jig into the motor plate from behind, and use
it to centre the magnet holder while the epoxy sets. Let the holder touch only
the shaft, not the motor base.

[`generated/parts.md`](generated/parts.md) lists every part with its mass.

## Assumed values to check on the real motor

Correct them in `parameters.yaml`, then generate again.

| Check | Assumed | Why it matters |
|---|---|---|
| End of the shaft, seen from the mounting face | Bare and level with the face | The encoder magnet is glued there. If it is recessed, make the holder longer (`magnet_web`) |
| Propeller adapter | 14 mm flange, 3 mm thick, M6 stud 14 mm long | The arm clamps on it |
| Screw depth in the motor base | 3.2 mm of screw goes in | A longer screw can damage the windings |
| Motor length | 26 mm (some sellers give only the 10 mm stator) | The bell should stand 6 mm out of the frame |
| Mounting holes | 16 and 19 mm apart, M3 (every seller agrees) | The slots take both |
| Winding resistance | 0.145 ohm per phase, scaled from sister motors | Heat; the ODrive measures it |
| Friction, cogging and rotor inertia | See the sheet | Controller tuning |
| Moving weight | 74 g without the motor's bell | Weigh the finished arm |

The arm needs at most 0.072 N·m to hold it level, about 3.2 A. That is 72% of the
0.10 N·m torque limit. The 5 A current limit is a cautious choice, because no
seller gives a rating without propeller airflow.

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

- The motor can reach about 8600 rpm at 24 V. Set the ODrive's current and velocity
  limits and an emergency stop before fitting the arm.
- The weight passes about 8 mm in front of the table edge, which can trap
  fingers. Put a screen around the arm's 250 mm circle, and stay out of its plane.
- The propeller nut can work loose, because the arm reverses direction and a
  propeller does not. Use a locking nut with threadlocker, paint a line across the
  nut and carrier, and check the line before each run.
- Nothing detects a glued magnet that slips. Before each run, let the arm hang
  still and check that the encoder reads zero.
- By hand estimate, the bolt bearing on the printed collar reaches the plastic's
  strength at roughly 370 rad/s. The 22 rad/s limit is far below that, but a
  runaway motor is not.
- PETG softens at about 70 to 80 °C. Feel or measure the motor's temperature
  during the first long runs.
