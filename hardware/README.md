# Double pendulum hardware

The motor turns the upper link. The lower link swings freely on ball bearings. Each
joint has an AS5048A magnetic encoder. Every size, mass and simulator value comes
from one file, [`parameters.yaml`](parameters.yaml), which gives each number its
unit, source and confidence.

**Assumed, not confirmed:** one motor, on the shoulder; a free elbow; one encoder on
each joint. No maker's 3D file of the ReadyToSky 5010 360 KV was found, so the silver
motor is modelled from the sizes that sellers publish.

| | Upper link | Lower link |
|---|---|---|
| Length | 150 mm, shoulder to elbow | 200 mm, elbow to end |
| Mass | 68.7 g | 33.4 g |
| Centre of mass from its joint | 67.3 mm | 77.9 mm |

Holding the upper link level takes 0.095 N·m, under the 0.10 N·m torque limit. The
guessed shoulder friction comes on top, so expect to swing the links up, not to lift
them slowly.

## How it goes together

The frame clamps to a table with its front face level with the table edge. The links
swing in front of it, 350 mm at full reach. [`generated/parts.md`](generated/parts.md)
lists every part with its mass.

- **Print** (PETG, solid, because the masses assume it): everything in
  `generated/print/`. `magnet_jig_tool` is a tool, not a part.
- **Cut**: aluminium tube 8 x 1 mm, one 119 mm and one 191 mm long, the second with
  two 3 mm cross holes 6 and 15.8 mm from its end; aluminium rod Ø5 x 35.5 mm, with a
  small flat for the set screw.
- **Buy**: motor with its propeller adapter and a locking nut, two AS5048A boards with
  6 x 2.5 mm diametric magnets, two MR105 bearings (oiled, not greased), two M8
  washers, M3 screws, nuts and heat-set inserts, M1.6 screws, epoxy, wire and
  connectors. Use stainless (A2) screws for the motor, because they sit 2.3 mm from
  a magnet.

1. Fit the motor. Push the jig into the motor plate from behind and use it to centre
   the shoulder's magnet holder while the epoxy sets. It may touch only the shaft.
2. Fit the empty drum. Slide the lid over the carrier's hub, pull the elbow's wires
   through the carrier and the upper tube, and join the plug in the hub's pocket.
3. Wind the ribbon loosely round the hub, lower both into the drum, and lay the
   ribbon's outer end in the slot. Clamp the carrier on the propeller adapter, then
   screw the lid down.
4. Press the bearings into the elbow housing, slide in the axle, and glue the magnet
   holder to its rear end. Solder the board, place it against its ledge and fit the
   cover.
5. Fit the lower link. Push a 2.5 mm pin or drill through the hub and housing: the
   elbow is now straight. Tighten the set screw on the flat and store this reading as
   the elbow's zero. **Take the pin out.** Hanging still, both joints should read
   within about 0.5° of zero.

## Cables

No cable crosses the elbow: its board sits on the upper link, and only a magnet turns
with the lower one. The cable crosses the shoulder as a flat ribbon wound in a drum.
The ribbon allows **540° each way from hanging**, with a quarter of the calculated
travel in reserve. The motor itself may only wind it to 360°, and the software stops
it before that. The rest is for a fall without power: when a balance fails near the
top, the links can go over the far side before they swing back.

**A plug in the drum pulls apart** if the ribbon still runs out, which is meant to save
the wires. It is a 6-way 1.27 mm pin strip and socket that only friction holds, on the
moving hub and in line with the ribbon. The elbow's reading is then lost, and the
software stops the motor. The loose half stays inside the drum.

- Put the sockets on the ribbon, which carries 3.3 V from the Raspberry Pi, and the bare
  pins on the hub.
- Contacts can touch as the plug parts. Feed the 3.3 V through a small resettable fuse
  at the Pi, about 100 mA, so that a short does not pull down its supply.
- Fit a 10 kΩ pull-up from MISO to 3.3 V at the Pi. An unplugged encoder then reads all
  ones, which the software rejects.
- Glue one half into the hub's pocket. Glue the other to the ribbon, so that the pull
  goes into the plug's body and not into the solder joints.
- Before the first run, pull on the ribbon with a luggage scale. The plug should let go
  between about 3 and 10 N, far below what the six wires carry. Leave pins out or
  choose a looser strip until it does. This has not been tested.
- After every fall, turn the links back to hanging and check that the ribbon is at
  rest. The software cannot count turns while it is off.

A capsule slip ring would allow endless turning, but typical ones rub with about
0.05 N·m, half of the motor's torque.

| Cable | Route | Connector |
|---|---|---|
| Motor, 3 wires | Out of the frame's top slot, under the saddle | 3.5 mm bullets |
| Elbow encoder, 6 x 30 AWG silicone, 1.16 m in the drum and about 1.4 m in all | Board, upper tube, carrier, drum, over the frame, saddle | 6-way, 2.5 mm |
| Shoulder encoder, same wire | Out of the rear cover, held by a cable tie | 6-way, 2.5 mm |

| Pin | Signal | Note |
|---|---|---|
| 1 | 3.3 V | Join VDD5V and VDD3V on the board, with 100 nF next to the chip |
| 2 | Ground | |
| 3 | Clock | Next to a ground, to keep noise down |
| 4 | Shoulder: ground. Elbow: MOSI | The elbow needs MOSI to read its magnet diagnostics |
| 5 | MISO | |
| 6 | Chip select | One for each encoder |

- Tie the shoulder board's MOSI to its own 3.3 V. The elbow's MOSI goes to the Raspberry
  Pi. [`../docs/bring-up.md`](../docs/bring-up.md) says where both encoders plug in.
- Both plugs look alike but are wired differently, so label them.
- The software runs the elbow's cable at 500 kHz and checks the parity of every word.
- Keep the encoder cables apart from the motor wires, and twist the motor wires.
- Fix the ribbon with a drop of flexible glue where it leaves the drum, so the plug
  outside carries no pull.

## Assumed values to check on the real parts

Correct them in `parameters.yaml`, then generate again.

| Check | Assumed | Why it matters |
|---|---|---|
| Encoder board outline | Round, 28 mm, with a flat edge 8.8 mm from the chip | Pockets in `encoder_plate`, `board_ring`, `elbow_housing` and `elbow_cover` |
| End of the motor shaft, seen from the mounting face | Bare and level with the face | The magnet is glued there; `magnet_web` sets the holder's length |
| Propeller adapter | 14 mm flange, 3 mm thick, M6 stud 14 mm long | The upper link clamps on it |
| Screw depth in the motor base | 3.2 mm of screw goes in | A longer screw can damage the windings |
| Motor length and holes | 26 mm; M3 at 16 and 19 mm | The slots take both hole spacings |
| Winding resistance | 0.145 ohm per phase | Heat; the ODrive measures it |
| Friction, cogging and rotor inertia | See the sheet | Controller tuning |
| Weight of each link | See the table above | Weigh the finished links |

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

- Both angles are 0 hanging down. Positive is counter-clockwise seen from the front, a
  right-handed turn about +X, the motor axis pointing out of the front.
- In the simulators the joints are `shoulder` and `elbow`, and the elbow is measured
  from the upper link. The motor is the actuator `motor`.
- `generated/plant_parameters.json` is in SI units. `com_offset_angle` is the small
  sideways lean of each link's centre of mass.
- The simulators add the rotor's inertia to the upper link. The JSON gives it
  separately, not inside `upper`.
- The simulators have no contacts, cogging torque or cable stiffness.
- MuJoCo follows the equations of motion much more closely than Gazebo, whose error
  grows in large swings that last more than about a second.

## Safety

Nothing here has been built or tested on a motor. Have someone qualified check it
before you use it.

- The motor can reach about 8600 rpm at 24 V. Set the ODrive's current and velocity
  limits and an emergency stop before fitting the links.
- The free link can whip round much faster than the shoulder. Put a screen around a
  circle of at least 400 mm radius, and stay out of its plane.
- The elbow passes about 4 mm in front of the table edge, which can trap fingers.
- The propeller nut and the hub's set screw can work loose, because the links reverse
  direction. Use a locking nut and threadlocker, paint a line across each joint, and
  check the lines before each run.
- Nothing detects a glued magnet that slips. Before each run, let the links hang still
  and check that both encoders read zero.
- PETG softens at about 70 to 80 °C. Measure the motor's temperature during the first
  long runs.
