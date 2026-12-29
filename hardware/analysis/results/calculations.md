# Hand calculations

Written by `calc.py`. Calculated, never measured.


## Mass and gravity

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Link 1 with quill | 236 | g | CAD, printed solid |  |  |
| Link 2 with elbow shaft and pulley | 90 | g | CAD, printed solid |  |  |
| Gravity torque of link 1, horizontal | 0.242 | N m | (m1 lc1 + m2 L1) g |  |  |
| Gravity torque of link 2, horizontal | 0.0132 | N m | m2 lc2 g |  |  |
| J1 at the shoulder, with rotor | 0.00343 | kg m2 | J + m2 L1^2 + ratio^2 Jr |  |  |
| J2, link 2 with shaft, pulleys and rotor | 0.000377 | kg m2 | same |  |  |
| Coupling m2 L1 lc2 | 0.000187 | kg m2 |  |  |  |

## Motors and belts

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Torque constant | 0.023 | N m/A | 8.27 / KV, KV of the listing: measure it |  |  |
| Joint torque at 5 A | 0.409 | N m | ratio 3.75, 95 % belts | at least 1.5 x 0.242 | ok |
| Current that holds link 1 horizontal | 2.96 | A |  |  |  |
| Copper loss of one motor at 5 A | 5.44 | W | 0.145 ohm per phase is an estimate |  |  |
| Copper loss holding link 1 horizontal | 1.9 | W | same |  |  |
| Motor speed at the joint speed limit | 573 | rpm | 16 rad/s at the joint, the speed trip |  |  |
| Back EMF at that speed | 1.59 | V |  | below 21 V | ok |
| Working pull of a motor belt at 5 A | 11.3 | N | motor torque / 10.19 mm | below 26.3 N | ok |
| Working pull of the elbow belt at 5 A | 22.6 | N | joint torque / 19.10 mm | below 26.3 N | ok |
| Tension to set in each span, motor belts | 10 | N | more than half of the working pull | at least 5.6 N | ok |
| Tension to set in each span, elbow belt | 15 | N | same | at least 11.3 N | ok |
| Teeth in mesh on the 32-tooth pulley | 11.7 | - | geometry | at least 6 | ok |
| Tap frequency of the free span, motor belts | 284 | Hz | 8 g/m of belt is an estimate: weigh it |  |  |
| Slack that the belt has without the idler | 0.6 | mm | arm 0.3 mm shorter than the belt asks for | between 0.44 and 1.10 mm, the travel of the idler | ok |
| Force of the idler on the belt at that tension | 2.8 | N | belt bent by 11 deg; pull the idler with a luggage scale |  |  |
| Tap frequency of the free span, elbow belt | 155 | Hz | same |  |  |

## Speed and energy

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Energy of a fall from upright | 0.511 | J | no friction |  |  |
| Fastest free swing after that fall | 15.6 | rad/s | both links in line |  |  |
| Energy at the speed trip | 0.536 | J | 16 rad/s, both links in line |  |  |
| Speed of the tip at the trip | 4 | m/s | arm straight |  |  |
| Bus voltage if the capacitors took that energy | 43.3 | V | 824 uF from the maker's schematic of the board | why the brake resistor is needed |  |

## Steel shafts and bearings

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Inner shaft, belt pull at the shoulder | 7.56 | MPa | 30 N between bearings at -54 and 30 mm | below 150 MPa | ok |
| Rear end of the inner shaft, belt pull | 4.36 | MPa | 20 N, 9 mm behind the bearing | below 150 MPa | ok |
| Elbow shaft, 20 N sideways at the tip | 53.3 | MPa | 20 N x 110 mm, shaft with six flats | below 150 MPa | ok |
| Force on each elbow bearing in that case | 95.7 | N | bearings 23 mm apart | below 500 N (688, static rating about 500 to 600 N) | ok |
| Force on each shoulder bearing in that case | 133 | N | 6705 bearings 37.5 mm apart | below 800 N (6705, static rating about 800 N) | ok |
| Motor shaft, belt pull | 50.9 | MPa | 20 N, 16 mm in front of the assumed bearing | below 200 MPa | ok |

## Screws and inserts

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Pull on each upper insert of the quill, hand case | 134 | N | 20 N x 250 mm over 18.7 mm, two screws | below 250 N (M3 insert in PETG, half of 500 N: check on the coupon) | ok |
| Pull on each rear screw of the tower, hand case | 70.6 | N | 20 N forward, 410 mm above the deck | below 400 N (M4 insert) | ok |
| Force that holds a cradle before it slides | 280 | N | 2 x M4 at 700 N, friction 0.2 | above 2 x 31 N | ok |
| Pressure of the flats on link 2, clamp loose | 3.9 | MPa | six flats of 3.9 mm x 14 mm carry 0.41 N m, no friction | below 6 MPa, constant load in PETG | ok |
| Torque that the clamp of link 2 adds by friction | 0.717 | N m | M3 at 500 N, friction 0.2, half lost to creep: assumption. It only takes the play out | above 0.41 N m | ok |
| Pressure of the flats on the 120-tooth pulley, clamp loose | 3.03 | MPa | six flats of 3.9 mm x 18 mm carry 0.41 N m, no friction | below 6 MPa, constant load in PETG | ok |
| Torque that the clamp of the 120-tooth pulley adds by friction | 0.682 | N m | M3 at 500 N, friction 0.2, half lost to creep: assumption. It only takes the play out | above 0.41 N m | ok |
| Play of link 2 if its clamp is loose | 4.14 | deg | 0.14 mm of room across the flats; it cannot turn further |  |  |
| Push on a set screw that sits on a flat | 409 | N | joint torque on the edge of a cup point of 2 mm, no friction | below 1500 N (M3 thread in 4 mm of aluminium: estimate) | ok |

## Magnets

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Force of the three ribs on the magnet when new | 81 | N | ribs crushed at 45 MPa: assumption |  |  |
| Shear in the lip that holds the magnet, when new | 5.2 | MPa | that force on the edge of the lip | below 7.5 MPa, short load | ok |
| The same after half of it is lost to creep | 2.6 | MPa | same | below 3 MPa, constant load | ok |
| Torque that could turn the magnet in its cap | 0.675 | mN m | remanence 1.2 T in a stray field of 10 mT from the motor: assumption |  |  |
| Torque that holds it by friction alone, without glue | 36.4 | mN m | half of the force, friction 0.2 on both faces | above 10 times that | ok |

## Standing

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Mass of the whole robot | 4.14 | kg | CAD, solid prints; the real prints are lighter |  |  |
| The same with the infill of the print list | 3.83 | kg | estimate; used for the rest of this table |  |  |
| Push at the tip, arm up, that tips it forwards | 8.54 | N | 120 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Push at the tip, arm up, that tips it backwards | 10.5 | N | 148 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Push at the tip, arm up, that tips it sideways | 16.4 | N | 231 mm from the centre of mass to the middle of the feet; nothing holds the robot | above 5 N: a bump, not a person who leans on it | ok |
| Largest centrifugal force at the trip speed | 6.66 | N | both links in line at 16 rad/s; it acts only in the plane of the arm |  |  |
| Weight against that force and both motors, sideways | 2.67 |  | full force sideways and upwards at once, and both joints at 5 A | above 2 | ok |
| Weight against that force upwards, tipping forwards | 4.83 |  | the arm runs 17 to 40 mm in front of the shoulder | above 2 | ok |
| Friction coefficient that the feet need at that speed | 0.216 |  | sideways and upwards at once | below 0.5, rubber on a dry table (estimate) | ok |

## Electricity

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Largest power into both motors | 24.7 | W | 5 A and 16 rad/s together |  |  |
| Raspberry Pi, HAT and relay | 10.4 | W | 1.5 A at 5 V, converter 85 %, relay 1.6 W: estimates |  |  |
| Current from the 24 V supply | 1.46 | A |  | below 5 A | ok |
| Current through the inrush limiter when cold | 4.8 | A | 5 ohm | below the 40 A of the relay | ok |
| Heat in the hot inrush limiter at 2 A | 1.2 | W | 0.3 ohm hot is an estimate: keep 15 mm from plastic |  |  |
| Brake current at 27 V | 13.5 | A | 2 ohm | above the 0.9 A the motors can return | ok |
| Voltage lost in 1.5 mm2 wire, 2 x 0.6 m, 5 A | 71.2 | mV |  |  |  |

## Angles

| Quantity | Value | Unit | Basis | Limit | Result |
| --- | --- | --- | --- | --- | --- |
| Joint angle for one motor turn | 96 | deg | the start position must be known within half of this |  |  |
| Joint angle of one encoder step | 0.00586 | deg | 14 bits |  |  |
| Joint error from 0.8 deg at the motor encoder | 0.213 | deg | belt stretch not included |  |  |
