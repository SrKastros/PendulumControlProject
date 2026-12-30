# Assumptions

The model uses datasheets, sellers' pages and estimates. Check these on your own parts. The last column says what to
change. The column "confidence" of the [parts list](../hardware/parts.csv) shows it for every part. The [audit in Spanish](es/auditoria.md)
lists every bought part with its source.

## Before printing

| Assumed | How to check | If it differs |
| --- | --- | --- |
| Motor: 50 mm wide, 21.3 mm from the base to the face of the bell | Caliper | `MOTOR` in `hardware/cad/params.py` |
| Base holes on circles of 16 and 19 mm, bell holes on 12 mm, all M3 | Caliper | `MOTOR` |
| 3 mm of screw is safe in the motor's threads | Feel the depth with a toothpick | Washers, or other screws. **A long screw destroys the winding** |
| Encoder board: a disc of 17.0 mm with flat sides 14.0 mm apart, chip AS5048A in the middle between its two holes | Caliper; read the chip | `AS5048` |
| Magnet: cylinder of 6.0 x 2.5 mm, magnetised across | Caliper; a second magnet held flat over it turns | `MAG` |
| Bearings: 6707 is 35 x 44 x 5, 6705 is 25 x 32 x 4, 6702 is 15 x 21 x 4 mm | Caliper; turn them by hand, they run smoothly | `B6707`, `B6705`, `B6702` |
| M5 lock nuts: 8.0 mm across the flats, 5.0 mm high. O-rings: 1.0 mm thick | Caliper | `NUT5`, `ORING_GAP` |
| Rubber feet: 20.6 x 20.6 x 7.6 mm | Caliper | `PADS` |
| ODrive clone: 140.5 x 51.5 mm, holes 135.5 x 43.5 mm apart | Caliper | `ODRIVE_HOLES` in `parts.py` |
| Supply: 167 x 67 x 35 mm, mains socket in the middle of its end | Caliper | `PSU`, and the opening in `p10_base` |
| Raspberry Pi 3 Model B or B+ | Read the board | Sockets of a model 4 or 5 sit elsewhere: `PI_LAN` and `PI_USB` in `boards.py` |
| Printed holes come out right with 0.05 mm of extra room, printed shafts with 0.03 mm less | The test piece P00 | `FIT`, `JOURNAL`, `INSERT3`, `INSERT4` |

Generate everything again after a change: see [hardware/README.md](../hardware/README.md).

## Before connecting

| Assumed | How to check | If it differs |
| --- | --- | --- |
| Order of the encoder's small pads is **unknown** | Meter, from the legs of the chip: [wiring.md](wiring.md#the-encoder-boards) | |
| Motor is 360 KV | Label on motor or box | `KV` in the model, and the torque constant in `setup_odrive.py` |
| Board is a Makerbase ODrive 3.6 with two motor outputs | Label | Other boards have other connectors |
| Firmware is 0.5.1 | `setup_odrive.py` prints it | `firmware` in `config/drive.json`; only 0.5.1 and 0.5.6 work |
| Plus of the supply is in the middle of its plug | Meter | Swap the wires at the DC socket |
| Brake resistor is 2 ohm | Meter | Pass the value to `setup_odrive.py` |
| CAN board has a 12 MHz crystal | Read the print on it: 12.000 or 8.000 | `oscillator=` in [bring-up.md](bring-up.md) |
| Raspberry Pi 3, 4 or 5 with 40 pins | Look | On some Pi 5 systems the pins are on `/dev/gpiochip4`: `gpio_chip` in `config/drive.json` |

## During the first runs

| Assumed | How to check | If it differs |
| --- | --- | --- |
| 7 pole pairs | Calibration fails otherwise | `setup_odrive.py` |
| 0.145 ohm per phase | ODrive measures it | Heat of the motors in `calc.py` |
| 0.0230 N·m per ampere | Known weight on a lever | `setup_odrive.py`, `config` |
| 5 A is safe for the motors | Their temperature after ten minutes | Lower the current |
| Dry friction 0.019 N·m at each joint, viscous 0.00014 N·m·s | Turn slowly and read the torque in the log | `plant.py` |
| Links weigh 248 g and 64 g with their shafts, pulleys and bearings | Scale | Prints are not solid |
| The belts do not slip at 10 and 15 N of tension | Step tests with paint marks | More tension |
| The two M5 screws stay tight | Paint marks from the head to the plastic | Tighten them gently again, 0.3 N·m. The hexagon carries the torque even when that screw has lost its preload |
| The bearings take 8 N·mm at the shoulder and 8 N·mm at the elbow | Read the torque while a link turns slowly | Loosen the M5 a little, or sand the seat |
| Rubber on the table has a friction coefficient above 0.17 | Pull at the base with a luggage scale: more than 0.8 kg | Clean the feet, or fix the rails to the table |

## How much this matters

In simulation all controllers still follow the tour with 20 % more mass and 20 % more friction, with errors of up to 1.6°.
Peak torque then reaches the limit of 0.40 N·m, so heavier links leave no reserve.
