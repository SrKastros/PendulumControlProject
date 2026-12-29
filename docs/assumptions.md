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
| Shafts: 8.0 mm over the corners, 7.0 mm across six flats, 112 and 40 mm long, a clip 4 mm from one end, M4 thread in the ends | Caliper; an M4 screw by hand. They slide through a 688 bearing by hand | `REX` |
| Metal hubs: flange 32 x 3 mm, round part 16 mm, 13 mm high, four holes of 4 mm on 24 mm, two M4 set screws | Caliper; an M4 screw by hand shows whether the holes are threaded. Two shops give the same sizes, and the weight calculated from them in steel, 28.4 g, matches the 28.23 g of a third. About 10 g each: aluminium | `HUB`. In steel, link 2 has less reserve of torque, see the [calculations](../hardware/analysis/results/calculations.md) |
| Rubber feet: 20.6 x 20.6 x 7.6 mm | Caliper | `PADS` |
| 60-tooth pulleys: flange 44 mm at most, 16 mm high, 8 mm bore | Caliper | `PULLEY60` |
| ODrive clone: 140.5 x 51.5 mm, holes 135.5 x 43.5 mm apart | Caliper | `ODRIVE_HOLES` in `parts.py` |
| Supply: 167 x 67 x 35 mm | Caliper | `PSU` |
| Printed holes come out right with 0.05 mm of extra room | The test piece P00 | `FIT`, `INSERT3`, `INSERT4` |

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
| Links weigh 225 g and 97 g with their shafts and pulleys | Scale | Prints are not solid |
| The belts do not slip at 10 and 15 N of tension | Step tests with paint marks | More tension |
| The set screws of the metal hubs and pulleys stay tight | Paint marks from shaft to part | Tighten again with threadlocker. The end screw still holds link 2 on its shaft |
| Rubber on the table has a friction coefficient above 0.21 | Pull at the base with a luggage scale: more than 0.8 kg | Clean the feet, or fix the rails to the table |

## How much this matters

In simulation all controllers still follow the tour with 20 % more mass and 20 % more friction, with errors of up to 1°.
Peak torque then reaches the limit of 0.40 N·m, so heavier links leave no reserve.
