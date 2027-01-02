# Hand calculations

Written by `calc.py`. Calculated, never measured.


## Mass and gravity

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Link 1 with its hollow shaft | 248.3 | g | CAD, printed solid |  |  |
| Link 2 with its pulley and bearings | 64.2 | g | CAD, printed solid |  |  |
| Gravity torque of link 1, horizontal | 0.203 | N m | (m1 lc1 + m2 L1) g |  |  |
| Gravity torque of link 2, horizontal | 0.00991 | N m | m2 lc2 g |  |  |
| J1 at the shoulder, with rotor | 0.00295 | kg m2 | J + m2 L1^2 + ratio^2 Jr |  |  |
| J2, link 2 with shaft, pulleys and rotor | 0.000353 | kg m2 | same |  |  |
| Coupling m2 L1 lc2 | 0.000141 | kg m2 |  |  |  |

## Motors and belts

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Torque constant | 0.023 | N m/A | 8.27 / KV, KV of the listing: measure it |  |  |
| Joint torque at 5 A | 0.409 | N m | ratio 3.75, 95 % belts | at least 1.5 x 0.203 | ok |
| Current that holds link 1 horizontal | 2.48 | A |  |  |  |
| Copper loss of one motor at 5 A | 5.44 | W | 0.145 ohm per phase is an estimate |  |  |
| Copper loss holding link 1 horizontal | 1.34 | W | same |  |  |
| Motor speed at the joint speed limit | 573 | rpm | 16 rad/s at the joint, the speed trip |  |  |
| Back EMF at that speed | 1.59 | V |  | below 21 V | ok |
| Working pull of a motor belt at 5 A | 11.3 | N | motor torque / 10.19 mm | below 26.3 N | ok |
| Working pull of the elbow belt at 5 A | 22.6 | N | joint torque / 19.10 mm | below 26.3 N | ok |
| Tension to set in each span, motor belts | 10 | N | more than half of the working pull | at least 5.6 N | ok |
| Tension to set in each span, elbow belt | 15 | N | same | at least 11.3 N | ok |
| Teeth in mesh on the 32-tooth pulley | 11.7 | - | geometry | at least 6 | ok |
| Tap frequency of the free span, motor belts | 284.5 | Hz | 8 g/m of belt is an estimate: weigh it |  |  |
| Slack that the belt has without the idler | 0.6 | mm | nominal pitch length | between 0.44 and 1.10 mm, the travel of the idler | ok |
| Remaining belt length adjustment, outward | 0.164 | mm | geometric only, excludes belt tolerances, preload and elastic stretch | positive | ok |
| Remaining belt length adjustment, inward | 0.495 | mm | geometric only, excludes belt tolerances, preload and elastic stretch | positive | ok |
| Force of the idler on the belt at that tension | 2.8 | N | belt bent by 11 deg; pull the idler with a luggage scale |  |  |
| Tap frequency of the free span, elbow belt | 155 | Hz | same |  |  |

## Speed and energy

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Energy of a fall from upright | 0.426 | J | no friction |  |  |
| Equivalent speed at the bottom | 15.4 | rad/s | links constrained in line at equal speed, not a bound for independent links |  |  |
| Energy at the speed trip | 0.458 | J | 16 rad/s, both links in line |  |  |
| Speed of the tip at the trip | 4 | m/s | arm straight |  |  |
| Bus voltage if the capacitors took that energy | 41.1 | V | 824 uF from the maker's schematic of the board | why the brake resistor is needed |  |

## Printed shafts

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| A printed 8 mm elbow shaft in place of the steel one | 43.8 | MPa | 20 N sideways at the tip, 110 mm: the reason why these shafts are thicker | 7.5 MPa across the layers: it breaks |  |
| Diameter that a solid shaft standing on the printer needs | 14.4 | mm | same load at 7.5 MPa |  |  |
| Elbow post of 25 mm, same load | 1.46 | MPa | with the pocket of its nut; the steel screw is not counted | below 7.5 MPa | ok |
| Hollow shaft of 35 mm at its front bearing | 1.34 | MPa | 20 N sideways, 250 mm | below 7.5 MPa | ok |
| Inner shaft at the root of its hexagon, elbow belt | 0.391 | MPa | 30 N, 3.0 mm beside the front bearing, without the help of the screw | below 3 MPa, constant | ok |
| Belt of motor 1 from the middle of the central bearing | 1.75 | mm | position in the 3D model | below 4 mm | ok |
| Belt of motor 2 from the middle of the rear bearing | 2.3 | mm | position in the 3D model | below 4 mm | ok |
| Elbow belt from the middle of the bearing in the lid | 3 | mm | position in the 3D model | below 4 mm | ok |
| Hollow shaft at its central bearing, belt of motor 1 | 0.0094 | MPa | 20 N, constant | below 3 MPa, constant | ok |
| Shear in the inner shaft at 5 A | 0.444 | MPa | 0.41 N m, body of 16.8 mm | below 1.7 MPa, constant (3 MPa / 1.73) | ok |
| Twist of the inner shaft at 5 A | 0.392 | deg | 60 N m/rad over 75 mm; the encoder does not see it |  |  |
| The same while link 2 is held horizontal | 0.0095 | deg | its weight only |  |  |
| Twisting frequency of link 2 on that shaft | 129.2 | Hz | shaft alone; the elbow belt lowers it | above 20 Hz, about ten times the bandwidth of the loops (estimate) | ok |
| Front pulley gives way to the belt by | 0.00198 | mm | bending of the inner shaft between its bearings, taken as 15 mm thick all along | below 0.1 mm | ok |
| Pressure on the six sides of the hexagon at 5 A | 0.946 | MPa | torque on the outer half of each side | below 6 MPa, constant | ok |

## Bearings and free rotation

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Force on each elbow bearing, 20 N sideways at the tip | 127.9 | N | bearings 17.2 mm apart | below 420 N (6705, half of its static rating of 841 N) | ok |
| Force on each shoulder bearing in that case | 98.3 | N | 6707 bearings 50.8 mm apart | below 815 N (6707, half of its static rating of 1630 N) | ok |
| Force on the front bearing of the inner shaft | 29 | N | elbow belt, constant | below 290 N (6702, half of its static rating of 583 N) | ok |
| Friction of the shoulder bearings | 7.5 | N mm | belt pull and O-ring; coefficient 0.002, doubled: estimates | below 5 % of the 409 N mm of the motor | ok |
| Friction of the elbow and of the inner shaft | 8.33 | N mm | same | below 5 % of the 409 N mm of the motor; the weight of link 2 gives 9.9 | ok |

## What keeps the shafts in

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Hub cap of the elbow if link 2 is pulled off with 100 N | 0.849 | MPa | shear round the cap where the bearing presses on it | below 7.5 MPa | ok |
| Stop ring of the hollow shaft if link 1 is pulled off with 100 N | 0.702 | MPa | ring of 1.25 mm that touches the inner ring | below 15 MPa | ok |
| Pull on each of its four M3 inserts | 25 | N | same | below 250 N | ok |
| Stop cap of the inner shaft if it is pulled forwards with 100 N | 2.52 | MPa | ring of 0.8 mm that touches the inner ring; a steel washer of 15 mm backs it | below 15 MPa | ok |
| Shear in that cap round the washer | 0.884 | MPa | same | below 7.5 MPa | ok |
| Pull on each M3 of the bearing keeper, inner shaft pushed backwards with 100 N | 33.3 | N | three screws | below 250 N | ok |
| Pressure on the collar of the keeper in that case | 1.6 | MPa | collar of 1 mm on the outer ring | below 15 MPa | ok |
| Pressure of the M5 on the end of the hexagon | 2.72 | MPa | 300 N, about 0.3 N m with a short key | below 6 MPa, constant | ok |
| Pressure of the washer under its head | 5.48 | MPa | washer of 10 mm on the front pulley | below 6 MPa, constant | ok |
| Torque that this screw holds by friction, before the hexagon works | 0.252 | N m | friction 0.2 at 4.2 mm: assumption | above the 0.010 N m that link 2 needs | ok |
| Preload in the elbow post | 0.739 | MPa | same 300 N | below 6 MPa, constant | ok |
| Motor shaft, belt pull | 50.9 | MPa | 20 N, 16 mm in front of the assumed bearing | below 200 MPa | ok |

## Screws and inserts

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Pull on each upper insert of the hollow shaft, hand case | 104 | N | 20 N x 250 mm over 24 mm, two screws | below 250 N (M3 insert in PETG, half of 500 N: check on the coupon) | ok |
| Pull on each rear screw of the tower, hand case | 70.6 | N | 20 N forward, 410 mm above the deck | below 400 N (M4 insert) | ok |
| Force that holds a cradle before it slides | 280 | N | 2 x M4 at 700 N, friction 0.2 | above 2 x 31 N | ok |

## Magnets

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Force of the three ribs on the magnet when new | 81 | N | ribs crushed at 45 MPa: assumption |  |  |
| Shear in the lip that holds the magnet, when new | 5.2 | MPa | that force on the edge of the lip | below 7.5 MPa, short load | ok |
| The same after half of it is lost to creep | 2.6 | MPa | same | below 3 MPa, constant load | ok |
| Torque that could turn the magnet in its cap | 0.675 | mN m | remanence 1.2 T in a stray field of 10 mT from the motor: assumption |  |  |
| Torque that holds it by friction alone, without glue | 36.4 | mN m | half of the force, friction 0.2 on both faces | above 10 times that | ok |

## Encoder boards

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Clip presses the board into its pocket, each foot | 4.89 | N | bridge bent by 0.22 mm, PETG with 1600 MPa | a board weighs 0.03 N | ok |
| Stress in the clip, always there | 5.92 | MPa | the bend is given, so it falls as the plastic creeps | below 15 MPa once, then it relaxes | ok |
| Clips that would leave play towards the magnet | 0.0998 | % | board +-0.16 mm, two prints +-0.1 mm, assumed as 3 sigma | below 1 % | ok |
| Play of the board sideways in its pocket | 0.1 | mm | drawn, each way; the print adds or takes about 0.1 | chip to magnet within 0.25 mm |  |
| Turn of the board that this allows | 1.19 | deg | flat sides 9.6 mm long; a fixed turn is part of the zero that is set |  |  |
| Play of a pin in a hole of the board | 0.125 | mm | a second stop: the pins pass through both holes into the cradle | more than the pocket | ok |
| Room for the wires below the board | 30.1 | mm2 | 9 mm wide, from the bottom of the board to the cradle; five wires of 1.1 mm need 6 mm2 | above 12 mm2 | ok |

## Standing

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Mass of the whole robot | 4.53 | kg | CAD, solid prints; the real prints are lighter |  |  |
| The same with the infill of the print list | 4.19 | kg | estimate; used for the rest of this table |  |  |
| Push at the tip, arm up, that tips it forwards | 9.36 | N | 120 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Push at the tip, arm up, that tips it backwards | 11.5 | N | 148 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Push at the tip, arm up, that tips it sideways | 18.1 | N | 233 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Largest centrifugal force at the trip speed | 5.57 | N | both links in line at 16 rad/s; it acts only in the plane of the arm |  |  |
| Weight against that force and both motors, sideways | 3.49 |  | full force sideways and upwards at once, and both joints at 5 A | above 2 | ok |
| Weight against that force upwards, tipping forwards | 6.33 |  | the arm runs 17 to 40 mm in front of the shoulder | above 2 | ok |
| Friction coefficient that the feet need at that speed | 0.157 |  | sideways and upwards at once | below 0.5, rubber on a dry table (estimate) | ok |

## Electricity

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Largest power into both motors | 24.7 | W | 5 A and 16 rad/s together |  |  |
| Raspberry Pi, HAT and relay | 10.4 | W | 1.5 A at 5 V, converter 85 %, relay 1.6 W: estimates |  |  |
| Current from the 24 V supply | 1.46 | A |  | below 5 A | ok |
| Current through the inrush limiter when cold | 4.8 | A | 5 ohm, initially discharged bus | relay make rating for capacitive load unknown |  |
| Heat in the hot inrush limiter at 2 A | 1.2 | W | 0.3 ohm hot is an estimate: keep 15 mm from plastic |  |  |
| Air in the base above the room, both motors always at full power | 14.8 | K | 10 W lost in supply, drive, limiter and converter through 0.16 m2 of plastic at 4 W/m2K: estimates; the vents help and are not counted | below 25 K: the supply may run up to 70 C, with less power | ok |
| Brake current at 27 V | 13.5 | A | 2 ohm, fully on |  |  |
| Brake pulse power at 27 V | 364.5 | W | 2 ohm, fully on | 50 W nominal, pulse duration and cooling unknown |  |
| Voltage lost in W5 + W6 + W7a + W7b + W8 | 74.8 | mV | 1.26 m, 5 A, 1.5 mm2, copper only at 0.0178 ohm mm2/m, excludes contacts |  |  |
| Wire heating in W5 + W6 + W7a + W7b + W8 | 0.374 | W | same current assumption |  |  |
| Voltage lost in W12 supply and return | 17.1 | mV | 0.48 m, 1.5 A, 0.75 mm2, copper only at 0.0178 ohm mm2/m, excludes contacts |  |  |
| Wire heating in W12 supply and return | 0.0256 | W | same current assumption |  |  |

## Angles

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Joint angle for one motor turn | 96 | deg | for one known motor revolution, zero is ambiguous after multiple turns |  |  |
| Joint angle of one encoder step | 0.00586 | deg | 14 bits |  |  |
| Joint error from 0.8 deg at the motor encoder | 0.213 | deg | belt stretch not included |  |  |
