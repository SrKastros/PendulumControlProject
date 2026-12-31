# What to measure

The model uses datasheets, sellers' pages and estimates. Measure the sizes in [step 1 of the building guide](build.md#1-buy-and-measure)
before you print. `confidence` in the [parts list](../hardware/parts.csv) says how sure each part is.

## Before connecting

| Assumed | How to check | If it differs |
| --- | --- | --- |
| Order of the encoder's small pads is **unknown** | Meter, from the legs of the chip: [wiring.md](wiring.md#the-encoder-boards) | |
| Motor is 360 KV | Label | `KV` in the model, torque constant in `setup_odrive.py` |
| Makerbase XDrive 3.6 with two motor outputs, firmware 0.5.1 | [xdrive.md](xdrive.md); `setup_odrive.py --identify` | `firmware` in `config/drive.json`: only 0.5.1 and 0.5.6 work. **Do not flash a clone,** it can hang |
| Plus of the supply is in the middle of its plug | Meter | Swap the wires at the DC socket |
| Brake resistor is 2 ohm | Meter | Pass the value to `setup_odrive.py` |
| CAN board has a 12 MHz crystal | Print on it: 12.000 or 8.000 | `oscillator=` in [bring-up.md](bring-up.md) |
| Raspberry Pi with 40 pins | Look | On some Pi 5 systems `gpio_chip` is `/dev/gpiochip4`, in `config/drive.json` |

## During the first runs

| Assumed | How to check | If it differs |
| --- | --- | --- |
| 7 pole pairs, 0.145 ohm per phase | Calibration of the ODrive | `setup_odrive.py`, heat in `calc.py` |
| 0.0230 N·m per ampere | Known weight on a lever | `setup_odrive.py`, `config` |
| 5 A is safe for the motors | Temperature after ten minutes | Lower the current |
| Dry friction 0.019 N·m at each joint | Turn slowly and read the torque in the log | `plant.py` |
| Links weigh 248 g and 64 g with shafts, pulleys and bearings | Scale | Prints are not solid |
| Belts do not slip at 10 and 15 N of tension | Paint marks | More tension |
| Rubber on the table has a friction coefficient above 0.17 | Pull the base with a luggage scale: more than 0.8 kg | Clean the feet, or fix the rails |

With 20 % more mass and friction all controllers still follow the tour in simulation, with errors of up to 1.6°. The peak torque then
reaches the limit, so heavier links leave no reserve.

## Not done yet

- Build the robot, and compare the simulated ODrive with the board.
- Measure friction, masses and torque constant, set them in the model, and train both networks again. `rl` must not move a motor before.
- Tune the loops inside the drive, which unlocks speed and position commands.
- Measure the loop timing on a Raspberry Pi.
- Train on a GPU. PhysX, Isaac Sim and the window of Gazebo were not tried.
- Choose a licence. Without one, others may not reuse this repository.
