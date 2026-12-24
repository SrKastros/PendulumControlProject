# Wiring guide

All parts can be bought, and every wire has a number. Nothing here has been built or tested yet.
**Have a qualified person check the mains side before you plug it in.**

![Wiring diagram: mains to 24 V supply, contactor, ODrive and motor, with the Pi on its own isolated supply](media/wiring.svg)

- [`wires.csv`](../hardware/electrical/wires.csv) lists every wire: both ends, signal, size, colour.
- [`parts.csv`](../hardware/parts.csv) lists every part of the rig with a link, what the source
  confirms, and what is still open.
- `python3 -m unittest discover -s hardware/electrical` checks the list against the pin tables and
  the software settings.

## Why it is wired like this

| Choice | Reason |
| --- | --- |
| Mean Well LRS-150-24, the type found in 3D printers | The rig needs under 40 W of its 156 W. Its over-voltage trip starts at 28.8 V, and the ODrive stops at 25.68 V |
| Brake resistor on the ODrive | The supply cannot take energy back. Falling links hold only about 0.24 J, but that could lift 1 mF from 24 V to 32 V |
| 1 ohm (R1) behind the contactor | Without it, charging the ODrive's capacitors could weld the contacts. It limits the current to 24 A, and the contactor allows 120 A. In use it costs about 0.3 V |
| An isolated 5 V supply before the contactor | The Pi stays on when the stop button cuts the motor, and motor noise stays out of the encoder at the elbow |
| CAN board on SPI1 | Many CAN boards use the elbow encoder's pins. This one does not, but it takes GPIO17, so the stop button uses GPIO26 |
| Both encoders over SPI | Firmware 0.5.1 cannot use the PWM output as a motor encoder, and at 1 kHz it is slow for the elbow |

## The encoder boards

The cable in the box has three wires, for the three large pads: ground (marked −), supply, and PWM
(marked P). **Do not use it.** Solder six wires to the row of eight small pads instead.

Nobody has published the order of the small pads, so find it first. With the board unpowered, set a
multimeter to continuity and touch each pad and these legs of the chip. Leg 1 is beside the dot; count
counter-clockwise, seen from above.

| Chip leg | Signal | Wire at the shoulder | Wire at the elbow |
| --- | --- | --- | --- |
| 11 and 12 | VDD5V and VDD3V, joined: 3.3 V | red | red |
| 13 | Ground | black and green | black |
| 2 | CLK | yellow | yellow |
| 3 | MISO | blue | blue |
| 4 | MOSI | none. Join it to 3.3 V on the encoder board | green |
| 1 | CSn | white | white |
| 14 | PWM | none | none |

Write the order down, and check for shorts between neighbours. **Never connect 5 V while VDD5V and
VDD3V are joined.** It can destroy the chip.

## Two small boards

Build both on perforated board, 50 x 30 mm. Pin 1 of each socket is marked with paint, and the plugs
are labelled ELBOW and SHOULDER. They look alike but must not be swapped.

| Socket pin | Board A, elbow (to the Pi) | Board B, shoulder (to ODrive J3) |
| --- | --- | --- |
| 1 | 3.3 V **through the 100 mA fuse** from pin 17 | 3.3 V, J3 pin 1 |
| 2 | Ground, pin 20 | Ground, J3 pin 2 |
| 3 | Clock, pin 23 | Clock, J3 pin 8 |
| 4 | MOSI, pin 19 | Ground |
| 5 | MISO, pin 21 | MISO, J3 pin 9 |
| 6 | Chip select, pin 24 | Chip select GPIO4, J3 pin 14 |

- **Board A** also has 10 kohm from MISO to 3.3 V and 1 kohm from GPIO26 (pin 37) to 3.3 V. Both go to
  the Pi's side of the fuse.
- **Board B** also has 1 kohm from GPIO6 (J3 pin 16) to 3.3 V, and the motor's temperature sensor:
  sensor from AVCC (J3 pin 6) to GPIO3 (J3 pin 13), then 3.3 kohm and 1 µF side by side from GPIO3 to
  AGND (J3 pin 7).

Glue the sensor to the fixed base of the motor with heat-conducting epoxy. The motor current falls
from 50 °C and the drive trips at 65 °C, before PETG softens. A broken sensor wire looks like a cold
motor, so the setup script refuses any reading outside 5 to 45 °C. Run it before each session.

## Mains voltage

Both mains voltages work with the same supply, inlet and fuses. Only the switch, the lead and usually
the wire colours differ. Ecuador has 120 V. Where the rig will be used is not confirmed.

| | 120 V, for example Ecuador | 230 V, for example Spain |
| --- | --- | --- |
| Switch on the supply | **115** (85 to 132 V) | **230** (170 to 264 V) |
| Fuses F3 and F4 | 5 x 20 mm, T 3.15 A, 250 V | The same |
| Current at full load | 3 A | 1.7 A. The rig itself uses under a quarter of either |
| Lead: C13 socket to | Type B plug, three pins (NEMA 5-15) | The local plug with earth, such as type F |
| Live, neutral, earth | Usually black, white, green | Brown, blue, green-yellow |
| Earth-fault protection | GFCI socket | 30 mA residual-current device |

The voltage ranges and currents are from the [supply's
datasheet](https://www.lucelight.it/media/alimentatori/st/AV00002415020_Datasheet%20.pdf). The rig needs
a socket with a working earth. Do not use a two-pin plug or an adapter that drops the earth pin. Live
and neutral may be swapped at a socket, so always unplug the lead before you open the box or change a
fuse.

## Build it in this order

Work with the mains lead unplugged and out of reach.

1. **Local voltage.** Measure the socket, or read the label of an appliance bought there. Set the
   supply's 115/230 V switch from the table under "Mains voltage", with nothing plugged in. **At 115 on a
   230 V socket the supply can be destroyed.** Write the setting on the housing beside the inlet.
2. **Mains wires.** Put both fuses in the inlet. Fit wires M1 to M7 with insulated tabs and lugs. Earth
   goes to the supply's case, and from there to one stud on the box, which also feeds the resistor
   plate, the inlet panel and the door. Cover the terminals.
3. **Check the mains side.** Continuity from the plug's earth pin to the supply's case, box, plate,
   inlet panel and door: below 1 ohm each. No continuity from live or neutral to earth, with the inlet's switch on.
4. **24 V alone.** Look at the 115/230 V switch once more. Connect only a multimeter, use a socket with
   earth-fault protection, and switch on. Adjust to 24.0 V. Switch off and unplug.
5. **24 V wires.** Fit P1 to P6, P11 to P14 and S1 to S3. Solder the 1N4007 across
   the contactor's coil, with the stripe on the +24 V side. Check that the stop button makes the
   contactor click and that the end of R1 has 24 V only while it is released.
6. **5 V.** Adjust the 5 V supply to 5.1 V before the Pi is connected. Then fit P15 to P18. Never plug a
   USB-C supply into the Pi as well.
7. **ODrive.** Fit P7 and P8 with the lead unplugged. Check the polarity of P7 and P8 twice: red on DC +, black on DC −. A swap can
   destroy the board. Fit the brake resistor (P9, P10).
8. **Signals.** Fit boards A and B, the CAN cable (C1 to C3) and the stop button's cable (S1 to S7).
   Close the CAN board's 120 ohm jumper for channel 0 and set the ODrive's switch to "CAN 120R".
   With everything off, CAN high to low must read about 60 ohm.
9. **Motor.** Connect it last, at stage 3 of the [bring-up](bring-up.md).

Pin 1 of J3 is 3.3 V. The pin numbers come from Makerbase's schematic; compare them with the print on
your board, and measure pin 1 before you connect board B.

## Routes and lengths

Cut lengths are in [`cables.md`](../hardware/generated/cables.md), generated from the 3D model. The
last column of `wires.csv` names the cable each wire belongs to. Cut the short links without a name on
the spot.

All motor and sensor cables enter the box through one 32 mm hole with a grommet, behind the motor. The
mains inlet and the network socket are on the rear wall, the stop button on the right side.

| Cable | Route | Rule |
| --- | --- | --- |
| Motor phases | Through the hole on the ODrive's side | Twisted. In the hole they pass 2 to 10 mm from the encoder wires; spread them apart straight after it |
| Shoulder encoder | Through the hole to board B | Six wires in a copper braid with heat-shrink tube over it. Solder the braid to ground at board B only. Bare braid must not touch the encoder, the motor or the box |
| Board B to J3 | Two shielded cables | One for the encoder (B1 to B5), one for the thermistor and the stop signal (B6 to B9). Shields to J3 pin 19, not at board B |
| Elbow encoder | Upper tube, plug, drum, hole, board A | About 2.3 m and unshielded. Keep it on the far side of the hole from the motor wires |
| Motor temperature | Beside the shoulder encoder | Twist the two wires |
| Stop button | One shielded cable | Six cores: white and brown carry 24 V, the others are signals |
| CAN | One twisted pair and a ground core | Do not use a shield as ground |
| Network | Patch cable to the rear socket | Needed because the closed steel box blocks Wi-Fi. Use an unshielded cable, so that the Pi stays isolated from earth |
| Mains | Under its own cover | Never beside signal cables |

**Test the narrow hole before the links are fitted.** With the motor turning at stage 3 of the
[bring-up](bring-up.md), run it for ten minutes. If the ODrive or the operator screen reports an encoder
fault that is absent with the motor off, put the elbow wires in a grounded braid too, grounded at board
A only.

- Every cable has a clamp where it enters a box, so that a pull never reaches a joint.
- Every stranded wire in a screw terminal gets a ferrule. Label both ends with the number from
  `wires.csv`.
- Nothing can reach the 400 mm circle of the links. Tie every loose loop.
- Keep the resistor plate away from plastic and wires. It can burn you if the brake sticks on.

## Audit

| Question | Answer |
| --- | --- |
| Can the stop button fail unnoticed? | It has three separate circuits. A broken wire in any of them stops the rig |
| Can the 24 V side feed the Pi's pins? | No shared ground: the 5 V supply and the CAN board are isolated. The test follows every wire |
| Does the CAN board share a pin with the encoder or the button? | No. The test compares the pins |
| Do the software settings match the wires? | Yes, tested for GPIO3, 4, 6 and 26 and for the SPI port |
| Voltage at the elbow encoder | At least 3.17 V with the fuse at its highest resistance; the chip needs 3.0 V |
| Load on the 24 V supply | At most about 30 W: Pi 17 W, motor 6 W at full torque and speed, contactor 2 W, ODrive's own use estimated |

**Still to check on the real parts:** the outline of the Makerbase board, the cutout for the mains
inlet, the order of the encoder's small pads, the hole spacing of the resistors, and which Raspberry
Pi you have. These need the parts in your hand; the 3D model keeps those places adjustable.
