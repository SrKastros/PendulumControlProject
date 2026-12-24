# Assumptions

Nobody could look at the motor and the board while this version was made, so these values were
chosen from sellers' pages, schematics and estimates. Check them on the real parts before you print
or connect anything. The last column says what to change.

## The mechanism itself

| Assumed | If it differs |
| --- | --- |
| Two links, with the only motor on the shoulder | With the motor on the elbow, the equations keep their form, but input, controllers and mechanism change |
| The elbow swings freely on ball bearings | A driven or braked elbow is another control problem |
| One AS5048A encoder on each joint | Without the elbow encoder the lower link cannot be balanced |

## Before printing the parts

| Assumed | How to check | If it differs |
| --- | --- | --- |
| The motor shaft ends bare and level with the mounting face | Look at the motor from below | Change `magnet_web`; without a visible shaft end the encoder needs another place |
| Motor is 26 mm long and 50 mm wide | Caliper | `motor_length`, `motor_diameter` |
| Holes 16 and 19 mm apart, M3, and 3.2 mm of screw is safe | Caliper; feel the depth with a toothpick | `motor_hole_spacing_*`, `motor_screw_l`. A long screw destroys the winding |
| Encoder boards are 15 x 17 mm with holes 12.6 mm apart, scaled from the photo of one | Caliper | `board_*` |
| ODrive board is about 140 x 50 mm | Ruler | `board_*`-style names in `parameters.yaml`. The tray has slots for other sizes |
| Shaft is 4 mm | Caliper | `motor_shaft_d` |
| Propeller adapter: 14 mm flange, 3 mm thick, M6 stud 14 mm long | Caliper | `adapter_*` |

These names are in `hardware/parameters.yaml`. Generate the files again after a change. The last
column of the [parts list](../hardware/parts.csv) names what is still open for every other part.

## Before connecting the motor

| Assumed | How to check | If it differs |
| --- | --- | --- |
| The message "360 kg" about the motor meant 360 KV | Label on the motor or box | `motor_kv`, `motor_kt`, and the torque constant in `setup_odrive.py` |
| Board is a Makerbase ODrive 3.6 with two motor outputs | Label and logo | A one-motor ODrive-S has other connectors and does not fit this wiring |
| Board is the 24 V version | Label; `setup_odrive.py` compares it with your multimeter | The 56 V version works with the same settings |
| Firmware is 0.5.1 | `setup_odrive.py` prints it | `firmware` in `config/drive.json`; only 0.5.1 and 0.5.6 are supported |
| Mains voltage where the rig is used is not known: 120 V or 230 V | Measure it | Set the switch on the supply first, see [wiring.md](wiring.md) |
| Supply is a Mean Well LRS-150-24 (24 V, 6.5 A) | Its label | Any 24 V supply of 5 A or more works, if its over-voltage trip lies above 25.7 V |
| Brake resistor is 2 ohm and 50 W | Multimeter | Pass the value to `setup_odrive.py` |
| Raspberry Pi 4 or 5 with an isolated CAN board as `can0` | Look | `can_interface` in `config/drive.json` |
| Stop button on GPIO26 | Wiring | `gpio_line` in `config/drive.json`. On some Pi 5 systems the pins are on `/dev/gpiochip4` |

## During the first runs

| Assumed | How to check | If it differs |
| --- | --- | --- |
| 7 pole pairs | ODrive calibration fails otherwise | `motor_pole_pairs`, `setup_odrive.py` |
| 0.145 ohm and 50 µH per phase | ODrive measures both | `motor_phase_r`, `motor_phase_l` |
| 0.0230 N·m per ampere | Known weight on a lever | `motor_kt`, `setup_odrive.py` |
| 5 A is safe without a propeller's airflow | Motor temperature after ten minutes | Lower `current_limit` and `torque_limit` |
| Dry friction 0.008 N·m at the shoulder and 0.0002 N·m at the elbow, viscous 0.00001 N·m·s | Let the links swing freely and fit the log | `friction_coulomb`, `friction_viscous` |
| Rotor inertia 2.5·10⁻⁵ kg·m² | Same log | `rotor_inertia`. It is 2% of the total |
| The links weigh 63 g and 28 g | Kitchen scale. The tip collar alone is calculated as 5.2 g | Sizes in `parameters.yaml`, or the printed parts are not solid |
| The plug in the shoulder cable lets go at 3 to 10 N | Pull it with a luggage scale | Leave pins out, or use a looser strip |
| The shoulder cable needs no torque | Turn the upper link by hand | Not modelled |
| No noticeable cogging | Turn the shaft by hand | Not modelled. The controllers may shake near upright |

## How much this matters

The network was trained with 20% more and less mass and friction. The PID, MPC
and swing-up are computed from the parameter file. In simulation they still work with 20% more or
less mass near upright, and with 10% during the swing-up. So correct the file first and tune later.
