# The motor drive: XDrive 3.6

The robot uses a Makerbase XDrive 3.6, a copy of the ODrive 3.6. It speaks the same protocol, but
[ODrive gives no support for it](https://discourse.odriverobotics.com/t/unable-to-upgrade-odrive-3-6-56v-from-0-5-1-to-0-5-6-with-odrivetool/13756).
"ODrive" in the code and the guides means this protocol and this board.

## Is it the right one?

Read the name on the board and count the motor outputs. Three boards have similar names:

| Board | Motors | Fits |
| --- | --- | --- |
| **XDrive 3.6**, about 140 x 50 mm | **2**, marked M0 and M1 | **Yes** |
| XDrive-S | [1](https://ffbeast.github.io/docs/en/connection_odrive.html) | No |
| XDrive Mini, [63 x 58 mm](https://robosap.in/product/makerbase-xdrive-mini-high-precision-brushless-servo-motor-controller-based-on-odrive3-6-with-as5047p-on-board/) | [1](https://discourse.odriverobotics.com/t/open-source-firmware-for-the-mks-xdrive-mini-based-on-odrive-v0-5-6/14820) | No |

Then connect USB, with the motors unplugged, and let the board describe itself. This only reads:

```sh
pip install odrive==0.5.1.post0
python3 hardware/odrive/setup_odrive.py --identify
```

## What is different from an ODrive

| | XDrive 3.6 | What this project does |
| --- | --- | --- |
| Firmware | 0.5.1, [identical to the official one](https://github.com/makerbase-mks/ODrive-MKS/issues/5) according to one owner | `"firmware": "0.5.1"` in `config/drive.json`: the program asks for angles, current and voltage, because 0.5.1 does not send them |
| Update | [`odrivetool` does not recognise the board](https://discourse.odriverobotics.com/t/unable-to-upgrade-odrive-3-6-56v-from-0-5-1-to-0-5-6-with-odrivetool/13756), and [owners report that newer firmware does not turn the motors](https://github.com/makerbase-mks/ODrive-MKS/issues/5) | Stays on 0.5.1. **Never run `odrivetool dfu`** |
| Tool | Documentation online is for newer firmware | `odrive==0.5.1.post0` and `setup_odrive.py`, which refuses a version it does not know |
| Voltage | 56 V version, assumed; the robot runs it at 24 V | The script compares the board's reading with your meter |
| GPIO | [1, 2 and 6 to 8 have noise filters](https://docs.odriverobotics.com/v/0.5.5/pinout.html), as on the ODrive | Both chip selects use pins without one, GPIO 4 and 5 |

## Measure before you print the floor

The 3D model uses the maker's drawing of the ODrive 3.5. Shops give only 140 x 50 mm for the copy, so check yours:

| Measure | The model uses | If it differs |
| --- | --- | --- |
| Board, length x width | 140.5 x 51.5 mm | `ODRIVE0` and `odrive()` |
| Four holes, centre to centre | 135.5 x 43.5 mm | `ODRIVE_HOLES` in `hardware/cad/parts.py` |
| First hole to the board's edges | 2.5 and 4.0 mm | the same |
| Capacitors and heat sink, height from the board | capacitors on top, no heat sink, 16 mm free between floor and board | Raise `ODRIVE0` |
| Order of M0, M1, AUX, DC and J3 along the edges | as in the [wiring pictures](wiring.md) | Cut the cables to suit |

Printing only the four posts of `P11_base_floor` in the slicer is a quick fit test.

## Not known yet

The design assumes the board that Makerbase sells on AliExpress: XDrive 3.6, 56 V, two motors, firmware 0.5.1. Nobody has read the settings of this board or run this program with it. The simulated drive copies firmware 0.5.1 from its published
source; whether Makerbase changed anything will show in `--identify` and in stages 1 and 2 of [bring-up.md](bring-up.md), which turn no motor.
