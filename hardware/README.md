# Double pendulum hardware

A motor turns the upper link, and the lower link swings freely on ball bearings. Each
joint has an AS5048A magnetic encoder. Behind the motor, one steel box holds the 24 V
supply, the ODrive, the Raspberry Pi and all the wiring.

Nothing has been built or tested yet.

![The rig](pictures/double-pendulum.png)

| What | File |
|---|---|
| Every part of the rig, with links, and which sizes are unconfirmed | [`parts.csv`](parts.csv) |
| Every size, with its source and confidence | [`parameters.yaml`](parameters.yaml) |
| Length and ends of every cable | [`generated/cables.md`](generated/cables.md) |
| Parts to print | `generated/print/` |
| Full assembly | `generated/cad/pendulum.step` |
| Simulator models | `generated/mujoco/`, `generated/gazebo/` |

**Assumed:** one motor, on the shoulder; a free elbow; one encoder on each joint.

| | Upper link | Lower link |
|---|---|---|
| Length | 150 mm, shoulder to elbow | 200 mm, elbow to end |
| Mass | 62.8 g | 27.5 g |
| Centre of mass from its joint | 63.2 mm | 71.2 mm |

Holding the upper link level takes 0.079 N·m, under the 0.10 N·m torque limit.

## Before you order or print

Measure these on the parts you have, correct `parameters.yaml` and generate again:

| Check | Used in the model | What it changes |
|---|---|---|
| Encoder board: outline and hole distance | 15 x 17 mm, holes 12.6 mm apart | `encoder_bridge`, `elbow_cover` |
| Motor length | 26 mm | `frame` and every part in front of it |
| Motor shaft at the mounting side | Level with the face | Magnet holder and its gap |
| Propeller adapter | 14 mm flange 3 mm thick, M6 stud 14 mm long | `carrier` |
| Motor mounting holes | M3, 16 and 19 mm apart | `frame`; its slots take both |
| ODrive board | 140 x 50 mm | `drive_tray`; its slots take other sizes |

The other unconfirmed sizes are in the last column of `parts.csv`. They only need a hole
marked from the part itself.

## Assembly

Print the parts in PETG, solid, because the masses assume it. Print `mains_cover` in
the UL94 V-0 PETG from the parts list. `magnet_jig_tool` and `drill_template_tool` are
tools, not parts of the rig.

![The electronics box from above, without its lid](pictures/electronics-box.png)

**Motor module**

1. Set the inserts: four M4 in the frame's back, four M3 in its front, two M3 for the
   encoder bridge, one M3 in the lower hub.
2. Screw the motor to the frame with the stainless M3 x 8 screws. Only 3.2 mm may go into
   the motor: a longer screw can damage the windings.
3. Glue the shoulder's magnet to the motor shaft with the jig. Epoxy must touch only the
   shaft, not the motor's base.
4. Solder the shoulder encoder, screw it to the bridge with its chip facing the magnet,
   and screw the bridge to the frame. The gap from chip to magnet is 1.5 mm.

**Links**

5. Wear a dust mask and gloves, and cut the carbon tubes wet with a fine saw: 119 mm and
   191 mm. Sand the ends. Carbon dust conducts, so keep it away from the electronics.
6. Pull the elbow's wires through the carrier and the upper tube. Clamp the tube in the
   carrier and the elbow housing, with a little epoxy. Tighten the clamps only until the
   tube no longer turns.
7. Press in the bearings, slide in the axle, and glue the magnet holder to its rear end.
   Screw the elbow's encoder board to the cover and close the cup.
8. Glue the end plug into the lower tube, fit the collar against it, and clamp the tube
   in the hub.
9. Put a 2.5 mm pin through hub and housing to hold the elbow straight, then tighten the
   set screw on a small flat filed on the axle. **Take the pin out.**

**Cable drum**

10. Wind the ribbon loosely round the carrier's hub and lower both into the drum, with
    the lid behind the arm. Lead the ribbon's outer end through the frame's tunnel. The
    connector does not fit the 6 mm tunnel, so push its contacts into the housing
    afterwards.
11. Clamp the carrier on the propeller adapter with the locking nut. Screw the lid down.

**Electronics box**

12. Lay the box on its back on the baseboard, with the gland plate away from the pendulum.
    Tape the drill template to the front wall, centred at half the box's depth. Drill
    four 4.5 mm holes and one 32 mm hole, remove the burrs and fit the grommet.
13. Pass the cables through the grommet, then bolt the motor module on from inside with
    four M4 x 40 screws and washers.
14. Cut the openings for the mains inlet, network socket and stop button.
15. Mount the supply, DIN rail, resistor plate, trays and boards on the mounting plate as
    the picture and the STEP file show. The resistors get hot: keep them on the metal
    plate, with heat paste, and no wire touching them.
16. Clamp the baseboard to the table, with the box's front wall level with the table's
    edge. The links swing in front of it.

## Cable guide

Cut lengths are in [`generated/cables.md`](generated/cables.md). They include a tenth more
for bends and 80 mm for stripping. The pins are in
[`../docs/wiring.md`](../docs/wiring.md).

- **Entry points.** All motor and sensor cables enter through the one 32 mm hole behind the
  motor. Mains and network are on the rear wall, and the stop button is on the right side.
- **Fixing.** Hold every cable down with a stick-on mount and a tie at each corner of its
  route, and at least every 80 mm. Tie it within 30 mm of each terminal.
- **Power and signals.** Twist the three motor wires. Keep them on the ODrive's side of the
  hole and the encoder wires on the other. In the hole itself they are only 2 to 10 mm
  apart, so put the shoulder encoder's wires in a copper braid, grounded at board B only.
  Cover the whole braid with heat-shrink tube: bare copper must not touch the encoder, the
  motor or the box. The hole has room for a second braid if the elbow's wires need one.
- **Encoder pads.** Use the eight fine pads. The three big pads give PWM, so the cable
  supplied with the board stays unused. Before soldering, find each pad's signal with a
  meter from the chip's legs: 1 chip select, 2 clock, 3 MISO, 4 MOSI, 11 VDD5V, 12 VDD3V,
  13 ground. Join VDD5V and VDD3V and feed them 3.3 V.
- **Nothing crosses the elbow.** Its board sits on the upper link, and only a magnet turns
  with the lower one.
- **The shoulder** is crossed by a flat ribbon of six wires, wound in the drum. It allows
  540° each way from hanging, with a quarter of the calculated travel in reserve. The
  software stops the motor well before that. After every fall, turn the links back to
  hanging and check that the ribbon is at rest: the software cannot count turns while it
  is off.
- **A plug in the drum pulls apart** if the ribbon still runs out, which is meant to save
  the wires. Put the sockets on the ribbon, which carries 3.3 V, and the pins on the hub.
  Glue each half by its body, so that no pull reaches the solder. Test that it lets go
  between 3 and 10 N.
- **Network.** The closed steel box blocks the Raspberry Pi's wireless link, so use the
  network socket on the rear wall. Use an unshielded patch cable inside the box, which keeps
  the Pi isolated from the earth.

### Mains side

Mains voltage can kill. **Someone qualified must wire or check this side before it is
plugged in.**

- The printed cover encloses the back of the inlet, the supply's terminals and all three
  mains wires. No opening in the model is wider than 5 mm. Take the cover off only with
  the mains plug pulled out, and wait for the supply to discharge.
- Use insulated crimp connectors on the inlet and ferrules at the supply. Tie the mains
  wires together, so that a loose one cannot reach the 24 V side.
- Take one earth wire from the supply to a stud on the box. From there, bond the box, its
  door, the mounting plate, the inlet panel and the resistor plate, each with a ring
  terminal on bare metal. The door needs its own strap, because hinges are not a reliable
  connection.
- Check with a meter that every metal part has a low resistance to the plug's earth pin.
- Set the supply's input voltage switch to your mains voltage before the first use.

## Audit

Checked by the tests in `tests/`, on the model only:

| Check | Result |
|---|---|
| Overlap of any two parts, including all 28 cables | None |
| Links turned through a full circle at both joints | Never touch a fixed part or a cable |
| Both ends of each fixed cable meet their parts | Yes |
| All electronics inside the box, 5 mm or more under the door | Yes |
| Mains wires inside the cover, no opening over 5 mm | Yes |
| Encoder magnets | Centred, 1.5 mm from the chip |
| Mass and inertia, calculated a second way from the meshes | Agree within 0.3 % |
| MuJoCo and Gazebo against the equations of motion | Agree within the limits in the tests |

Not checked: strength, vibration, temperature inside the closed box, electrical noise on
the encoder wires, and how the real ribbon winds. Only a built rig can show these. The box
has no fan. Its losses are estimated at 20 W, which should warm it by about 8 K. Measure
the temperature during the first long run.

## Safety

Have someone qualified check the rig before you use it.

- The motor can reach about 8600 rpm at 24 V. Set the ODrive's limits and test the stop
  button before fitting the links.
- The free link can whip round much faster than the shoulder. Put a screen around a circle
  of at least 400 mm radius, and stay out of its plane.
- Links can trap fingers against the table's edge and the box.
- The propeller nut and the set screw can work loose, because the links reverse direction.
  Use a locking nut and threadlocker, paint a line across each joint, and check the lines
  before each run.
- A glued magnet can slip. The software checks both encoders while the links hang before a
  run and while they balance, but not during the swing-up. Paint a line across each holder.
- PETG softens at about 70 to 80 °C. Check the motor's temperature in the first runs.

## Generate and test

```sh
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python -m pendulum_cad.generate
python -m pytest tests
```

The Gazebo tests need the Gazebo Harmonic Python bindings (`gz.sim8`) and are skipped
without them. If they belong to another Python, name it in the `GAZEBO_PYTHON`
environment variable.

```sh
python -m mujoco.viewer --mjcf=generated/mujoco/pendulum.xml
GZ_SIM_RESOURCE_PATH=generated/gazebo/models gz sim generated/gazebo/world.sdf
```

## Conventions

- Both angles are 0 hanging down. Positive is counter-clockwise seen from the front, a
  right-handed turn about +X, the motor axis pointing out of the front.
- In the simulators the joints are `shoulder` and `elbow`, and the elbow is measured from
  the upper link. The motor is the actuator `motor`.
- `generated/plant_parameters.json` is in SI units. `com_offset_angle` is the small
  sideways lean of each link's centre of mass.
- The simulators add the rotor's inertia to the upper link. The JSON gives it separately.
- The simulators have no contacts, cogging torque or cable stiffness.
- MuJoCo follows the equations of motion more closely than Gazebo, whose error grows in
  large swings that last more than about a second.
