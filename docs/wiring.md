# Wiring guide

Every wire has a number. Nothing here has been built or tested yet: have a qualified person check it before
considering any physical work. This design remains on hold pending [electrical and mechanical review](es/auditoria-fisica.md).
The motor bus is nominally 24 V. Regeneration and transients can raise it above that. The mains side stays inside the closed supply.

![Wiring diagram: supply, fuse, relay with stop button, ODrive with two motors and encoders, Raspberry Pi with CAN board](media/wiring.svg)

- [`wires.csv`](../hardware/electrical/wires.csv) lists every wire: both ends, signal, size, colour.
- [`parts.csv`](../hardware/parts.csv) lists every part with a link.
- `python3 -m unittest discover -s hardware/electrical` checks the wires against the pin tables and the software
  settings.

![Cables in the robot, seen from behind and above](media/build/cables_en.jpg)

## Cables

The table gives planning lengths from [cables.csv](../hardware/electrical/cables.csv). The total for each
conductor already includes 100 mm of service loop on W1, W2, W3, W4, W10 and W11. These loops have
not been checked with the floor open. W6 and W10 cover just the modelled segments. The lengths for
S1 (relay to button) and S3 (cut-out to relay) remain undetermined.

| Cable | Name | Ends | Wire | Estimate |
| --- | --- | --- | --- | --- |
| W1 | Phases of motor 1 | motor 1, to ODrive M0 A, B, C | 3 x 1.5 mm² silicone | 370 mm |
| W2 | Phases of motor 2 | motor 2, to ODrive M1 A, B, C | 3 x 1.5 mm² silicone | 420 mm |
| W3 | Encoder and thermistor of motor 1 | AS5048A and NTC of motor 1, to ODrive J3 | 8 x 0.14 mm² shielded | 420 mm |
| W4 | Encoder and thermistor of motor 2 | AS5048A and NTC of motor 2, to ODrive J3 | 8 x 0.14 mm² shielded | 400 mm |
| W5 | 24 V from the jack to the fuse | DC jack +, to fuse holder | 1.5 mm² | 150 mm |
| W6 | Fused 24 V to the relay and the stop button | fuse holder, to relay 30, stop button 11 | 1.5 mm², branch 0.5 mm² | 300 mm |
| W7a | Switched 24 V, relay to inrush limiter | relay 87, to NTC 5D-20 | 1.5 mm² | 140 mm |
| W7b | Switched 24 V, inrush limiter to ODrive | NTC 5D-20, to ODrive DC + | 1.5 mm² | 360 mm |
| W8 | 0 V from the jack to the ODrive | DC jack -, to ODrive DC - | 1.5 mm² | 310 mm |
| W9 | Brake resistor | resistor, to ODrive AUX | 2 x 1 mm² | 270 mm |
| W10 | Stop button and thermal cut-out to the relay coil | stop button 12, to cut-out, to relay 86 | 0.5 mm² | 270 mm |
| W11 | Stop button to the Raspberry Pi | stop button 13-14, to Pi pins 37 and 39 | 2 x 0.25 mm² | 280 mm |
| W12 | 5 V for the Raspberry Pi | converter, to Pi pins 4 and 6 | 0.75 mm² | 240 mm |
| W13 | 24 V for the converter | fuse holder and 0 V, to converter | 0.75 mm² | 400 mm |
| W14 | CAN | CAN HAT H, L, to ODrive J3 pins 4, 3 | twisted pair 0.25 mm² | 130 mm |

Go by the letters printed on your ODrive, not by the picture: M0, M1, AUX, DC + and DC −. On the
XDrive from Makerbase the terminals are placed like this:

| Terminal | Where | Goes to |
| --- | --- | --- |
| DC + and DC − | alone, on the **short side** | the 24 V |
| AUX | the one with two screws in the **middle of the long side** | the brake resistor |
| M0 and M1 | the ones with three screws on either side of AUX; M1 is the one next to DC | motor 1 and motor 2 |

**Never connect the brake resistor to DC:** it would stay on at 24 V, with almost 290 W.

The short link from relay 85 to ODrive DC − is 0.5 mm², 250 mm.

## Why it is wired like this

| Choice | Reason |
| --- | --- |
| Closed 24 V 5 A desktop supply | No mains wiring. The robot needs about 1.5 A |
| 7.5 A fuse straight after the DC socket | Provisional. The [GST120A24 supply](https://www.meanwell.com/Upload/PDF/gst120a/gst120a-spec.pdf) may enter hiccup protection before a fuse opens. Coordination with the 5 A socket and branches is unverified |
| Brake resistor on the ODrive | No sink is assumed. Dumping the model's 0.458 J of kinetic energy into 824 µF alone would raise 24 V to about 41 V |
| Thermal cut-out on that resistor, in the relay coil's circuit | Intended to drop the relay. Thermal delay, welded contacts and resistor pulse rating remain unresolved |
| Inrush limiter behind the relay | Charging the ODrive's capacitors could weld the contact. 24 V across a cold 5 Ω gives 4.8 A in this branch. Hot restart and contact ratings remain open |
| Diode 1N4007 across the coil, stripe at 86 | The coil's kick would wear out the button |
| 5 V converter before the relay | The Pi stays on when the button cuts the motors |
| Both encoders on the ODrive | It needs them to turn the motors, and sends the angles over CAN |

## XDrive connector J3

"ODrive" in these guides is the board that sits here: a Makerbase **XDrive 3.6**, see [xdrive.md](xdrive.md).

Pin 1 is 3.3 V. **Measure it before you connect anything**, and compare the numbers with the print on your board.

| Pin | Signal | Goes to |
| --- | --- | --- |
| 1 | 3.3 V | both encoders: VDD5V, VDD3V and MOSI joined on the board |
| 2 | 0 V | both encoders |
| 3, 4 | CAN low, CAN high | L and H of the CAN board |
| 5 | 0 V | shields of W3 and W4, at this end only |
| 6 | 3.3 V analog | one wire of each thermistor |
| 7 | 0 V analog | two resistors of 3.3 kohm, one to pin 12 and one to pin 13 |
| 8, 9 | clock, MISO | both encoders |
| 12 | GPIO2 | thermistor of motor 2 |
| 13 | GPIO3 | thermistor of motor 1 |
| 14 | GPIO4 | chip select of encoder 1 |
| 15 | GPIO5 | chip select of encoder 2 |

The chip selects use GPIO 4 and 5 because [GPIO 1, 2 and 6 to 8 have noise filters](https://docs.odriverobotics.com/v/0.5.5/pinout.html).

## The encoder boards

The cable in the box has three wires for the PWM output. **Do not use it.** Solder to the row of small pads instead.

Nobody has published the order of the small pads, so find it first. With the board unpowered, set a multimeter to
continuity and touch each pad and these legs of the chip. Leg 1 is beside the dot; count counter-clockwise, seen from
above.

| Chip leg | Signal | Wire |
| --- | --- | --- |
| 11, 12 and 4 | VDD5V, VDD3V and MOSI, joined: 3.3 V | red |
| 13 | 0 V | black |
| 2 | CLK | yellow |
| 3 | MISO | blue |
| 1 | CSn | white |
| 14 | PWM | none |

The brown and green wires of the cable go to the thermistor. Write the order down, and check for shorts between
neighbours. **Never connect 5 V while VDD5V and VDD3V are joined.** It can destroy the chip.

## Raspberry Pi and CAN board

- The CAN board sits on a stacking header. The wires of W11 and W12 are soldered to its long pins **under** the board:
  5 V on pin 4, 0 V on pin 6, stop button on pins 37 and 39. Sleeve each.
- Never plug a USB supply into the Pi at the same time.
- The stop signal closes when the button is pressed. The relay does the stopping, so this wire is only a message.
- Switch the 120 ohm on at both ends: the jumper of the CAN board and the switch of the ODrive.

## Order

Work with the mains plug pulled and out of reach.

1. **5 V.** Connect W5, W13 and the converter, without the Pi. Plug in and measure 4.9 to 5.2 V, plus at the right wire. Pull the
   plug. Then W12.
2. **Relay.** W6, W10 and the diode. Plug in: the relay clicks when the button is released, and drops when it is pressed.
   Pull the plug.
3. **ODrive.** W7a, W7b, W8, the link to relay 85, W9. Check red on DC +, black on DC − twice. **A swap destroys the
   board.**
4. **Signals.** W14, W11, then W3 and W4 into J3.
5. **Motors** last, at stage 3 of the [bring-up](bring-up.md).

Then make the measurements in step 13 of [build.md](build.md#13-wire-it).

## Rules

- Ferrules on every stranded wire in a screw terminal. Label both ends with the cable's number.
- Twist the three phases of each motor. Keep them away from W3 and W4.
- Tie every cable to adhesive tie mounts on the floor and the tower wall, at every corner and at least every 80 mm. Nothing may reach a belt or a pulley.
- The 15 mm design clearance around the hot inrush limiter is **not met** in the current layout.
  W7b and P11 are too close. Thermal isolation of the brake resistor also remains unverified.
