# Build the double pendulum

Step by step, from buying the parts to moving the robot to a position with PID. Spanish version:
[es/construir.md](es/construir.md).

> **Nobody has built this yet.** Every fit, screw and path was checked in the 3D model, and every load
> was calculated. Have someone qualified check the design, the wiring and the mount before you use it.

![All parts in their order](media/build/exploded_en.jpg)

You need: a printer of 220 x 220 x 250 mm, a soldering iron with a tip for inserts, hex keys 1.3 to
4 mm, an 8 mm socket for the M5 nut, a caliper, a multimeter, a luggage scale, safety glasses and epoxy. **Nothing has to be
sawn, filed or drilled:** every part is printed or bought in its final size. Allow about a week of printing and two days
of work. The parts have the numbers of the [parts
list](../hardware/parts.csv). In the pictures, new parts have colours and earlier ones are grey.

## 1. Buy and measure

Order **everything** on the [parts list](../hardware/parts.csv) before you print: buy, measure what arrives, then print. The PETG, bearings,
inserts and encoder boards are needed first, for the test piece of step 2. The prints depend on these sizes:

| Part | Measure | The model uses | If it differs |
| --- | --- | --- | --- |
| Motor | Both hole circles of the base, and the four holes in the bell | 16 and 19 mm; 12 mm | `MOTOR` in `hardware/cad/params.py` |
| Motor | Depth of the threads. Feel it with a toothpick | 3 mm of screw goes in | More or fewer washers. **A longer screw destroys the winding** |
| Motor | Length from base to bell face | 21.3 mm | `MOTOR["face"]` |
| Encoder board | Outline; the chip sits in the middle and says AS5048**A** | Disc of 17.0 mm with flat sides 14.0 mm apart; chip within 0.25 mm of the middle between the two holes | `AS5048` |
| Magnet | Diameter, thickness | 6.0 x 2.5 mm | `MAG` |
| Bearings | Two each of 6707, 6705 and 6702. Spin each by hand | 35 x 44 x 5, 25 x 32 x 4 and 15 x 21 x 4 mm | `B6707`, `B6705`, `B6702`. Take ZZ: rubber seals (2RS) brake more |
| M5 lock nut | Width across the sides, height | 8.0 and 5.0 mm | `NUT5` |
| ODrive (XDrive 3.6) | That it is [the one for two motors](xdrive.md). Outline, four holes, side of the terminals | 140.5 x 49.9 mm; 135.4 x 43.5 mm apart | `XDRIVE_HOLES` in `boards.py` |
| Supply | Size; where the mains socket sits on its end; plus is in the middle of the plug | 167 x 67 x 35 mm, socket in the middle | `PSU`; the opening is 46 x 28 mm in `p10_base` |
| Raspberry Pi | It is a model 3: LAN in the corner, two USB blocks beside it | Model 3 B. A 3 B+ is the same | A model 4 has LAN and USB in other places: change `PI_LAN` and `PI_USB` in `hardware/cad/boards.py` |

After a change, generate everything again as [hardware/README.md](../hardware/README.md) explains.

## 2. Print the test piece

Print `P00_test_piece.stl` in the PETG and with the settings of the real parts.

- A 6702 bearing goes into the small round seat and a 6705 into the large one with the thumb, and does not fall out.
- The stepped stub is a piece of both printed shafts. A 6702 slides on its thin step and a 6705 on its thick one, by hand and
  without play that you can feel.
- The hexagon on the tip of the stub goes into the six-sided hole with a firm push and does not turn in it.
- Melt in one M3 and one M4 insert. Hang 25 kg on neither, but pull hard by a screw: they must hold.
- Your encoder board drops into the round pocket with two flat sides and does not move sideways by more than 0.2 mm. If it
  does not fit, measure it and change `AS5048`: this is the part whose size comes from a photo. A 2.2 mm drill bit must pass through
  each hole of the board into the hole behind it: the pins of the clip P13 go there.

If a fit is wrong, change `FIT` (seats and hexagon), `JOURNAL` (shafts), `INSERT3` or `INSERT4` in `params.py` and print the piece again.

## 3. Print the parts

**You need not wait for everything.** Each part waits only for what it touches:

| Print | When |
| --- | --- |
| P02, P07, P08, P09, P14 to P23 | The test piece fits, and the bearings and the M5 nut measure what step 1 says |
| P01, P05, P06, P13 | Also, the length of the motor is right |
| P03 | Also, the holes in its base and the encoder board |
| P04, P12 | Also, the holes in its bell and the magnet |
| P10 | You have measured the supply and know which Raspberry Pi it is |
| P11, last | You have measured the ODrive, the supply and the 5 V converter (63 x 32 x 18 mm; if not, `BUCK`) |

All parts in PETG, 0.2 mm layers, 0.4 mm nozzle. The files already lie on the right side.

| File | Pieces | Walls, infill | Supports | About |
| --- | --- | --- | --- | --- |
| P01 tower | 1 | 5, 30 % | under the pads and ears | 482 g |
| P02 rear cover | 1 | 3, 20 % | none | 80 g |
| P03 motor cradle | 2 | 6, 100 % | yes | 49 g each |
| P04 pulley, 32 teeth | 2 | 4, 100 % | none; 0.12 mm layers | 6 g each |
| P05 hollow shaft with 120 teeth | 1 | 6, 100 % | none | 86 g |
| P06 inner shaft with 120 teeth | 1 | 6, 100 % | none | 52 g |
| P07 case of link 1 with the elbow post | 1 | 6, 100 % | only in the round recess at the shoulder | 111 g |
| P08 lid of link 1 | 1 | 6, 100 % | none | 24 g |
| P09 link 2 with 60 teeth | 1 | 6, 100 % | none | 44 g |
| P10 base housing | 1 | 4, 20 % | in the openings | 453 g |
| P11 floor | 1 | 4, 30 % | none | 230 g |
| P12 magnet cap | 2 | 4, 100 % | none; 0.12 mm layers | 1 g each |
| P13 encoder clip | 2 | 4, 100 % | none | 1 g each |
| P14 foot on the rail | 2 | 5, 40 % | none | 60 g each |
| P15 foot on the rail, mirrored | 2 | 5, 40 % | none | 60 g each |
| P16 pulley, 60 teeth | 1 | 4, 100 % | none; 0.12 mm layers | 10 g |
| P17 hub cap of the elbow | 1 | 4, 100 % | none | 3 g |
| P18 central bench | 1 | 5, 100 % | none | 42 g |
| P19 rear bench | 1 | 5, 100 % | none | 64 g |
| P20 keeper of the rear bearing | 1 | 4, 100 % | none | 4 g |
| P21 stop ring of the hollow shaft | 1 | 4, 100 % | none | 3 g |
| P22 stop cap of the inner shaft | 1 | 4, 100 % | none | 1 g |
| P23 crosspiece of the rails | 1 | 5, 100 % | none | 188 g |

- Twenty-three designs, 29 pieces, about 2.3 kg without supports. Buy 3 kg. The base fills a 220 mm bed, so print it without a brim.
- **The shafts print standing** (P05, P06, the post of P07 and the hub of P09): that makes them round, but a pull sideways
  opens their layers. So print them solid, slow (40 mm/s or less on the outside) and hot, with little cooling, and let
  the slicer put the seam in one line. Scrape that line off where a bearing sits. Keep the layers of P06 at least 10 s apart.
- **The arm must be solid** (P05 to P09): its weight is in the control program and its strength was
  calculated for solid parts.
- Remove every thread of plastic from the pulley teeth. Try a belt on each pulley: it lies flat all
  round.

## 4. Prepare

1. Melt in the inserts, straight and level with the surface: **M3:** four in the rear edge of P01, four
   in each end of P05, three in P19, four in the posts of P07, two in the encoder arm of each P03, four on the drive's posts of P11. **M4:** four in the
   pads inside P01, eight in its posts for the benches, four in its feet, four in the corners of P10, one in the relay's post of P11, two in P23.
2. Slide every bearing onto its printed shaft and into its seat once, before anything is assembled. A shaft that is too thick is
   sanded with a strip of paper of grit 240, going round. The largest care goes to the four
   round seats of the shafts: 6707 at P05, 6702 at P06 and P16, 6705 at the post of P07. Break the 0.3 mm skin across the hole of P16 with an M5 screw.
3. Solder 320 mm of shielded cable to encoder 1 and 300 mm to encoder 2, as the [wiring
   guide](wiring.md#the-encoder-boards) shows. Solder the two thermistor wires to the same cable.

## 5. Two motor modules

![Motor module 1](media/build/s01_motor_en.jpg)

Do this twice. The modules are equal.

1. Check the magnet: hold another magnet flat over it. It must turn it, not only attract it.
![The magnet goes between the ribs of the pulley and the lip of its cap](media/build/magnet_en.jpg)

2. Fix the magnet. Clean it with alcohol, put a **very small** drop of two-part epoxy on the wall of the pocket of P12 and
   press the magnet in from the side **without** the lip until it rests on the lip. It stands 0.1 mm out at the back. Wipe
   off what comes out and keep the front of the lip clean. Go on with step 3 while the glue is wet, then let it cure.
3. Put P04 on the bell and P12 on P04, its closed side with the lip outwards. One set of 4 x M3x20
   countersunk holds both, and three small ribs on the end of P04 press the magnet on its lip. Tighten crosswise by hand. Turn the motor: neither may wobble visibly.
4. **Lay a 300 mm belt round the pulley now.** Later it does not fit between pulley and encoder.
5. Slide the motor sideways into the cradle, between plate and encoder arm, its wires in the notch. Fix it with 4 x M3x12 and **two washers each**. Turn the motor by hand. **If it scrapes or gets harder to turn, take the screws out at once.** Look
   through the empty pocket: the magnet must sit in the middle between its two flat sides. Move the motor within the play
   of its screws until the caliper shows the same distance left and right, within 0.2 mm, and tighten again.
![Both pins of the clip pass through the holes of the encoder board into the cradle](media/build/encoder_en.jpg)

6. Drop the encoder board from behind into the pocket of the arm, chip towards the magnet and its row of pads down. The
   pocket has the shape of the board, round with two flat sides, and centres it by its edge. You must
   see through both of its holes into the arm. Keep the solder of the wires flat: they lie in the window between board and arm.
7. Lay the clip P13 over it, **its two pins through the two holes of the board**, and fix it with 2 x M3x8 button. Before you tighten,
   the clip stands 0.2 mm off the arm: that bend presses the board. Stop when it touches. If a pin does not go in, file
   the pin, never the board. Lead the five wires and the cable below the board and through
   the groove, and tie the cable with two cable ties: the ties take every pull, not the solder.
8. Glue the thermistor to the fixed part of the motor, away from the bell.

**Check:** about 1.1 mm of air between chip and cap (0.8 to 1.6 mm is good; a strip of three bank cards is too
thick, one fits). The board does not move when you push it with a finger, sideways, up or towards the motor. The bell turns freely. No screw end touches
copper: more than 1 megaohm between any phase and the screws. **Magnet:** when the epoxy has cured, and before the board goes
in, hold the motor still and turn another magnet in front of the cap. The magnet in the cap must not move.

## 6. Tower and hollow shaft

![Front bearing and hollow shaft from behind](media/build/s02_quill_en.jpg)

1. Press one 6707 bearing into the front of P01, up to the step. Press only on the outer ring.
2. Slide P05 through it from behind until its shoulder touches the bearing.

**Check:** the hollow shaft turns freely. It still tilts: its second bearing comes in the next step.

## 7. Motor 1 and the central bench

![Motor 1 from behind](media/build/s03_motor1_en.jpg)

1. Lay the free end of belt 1 over the pulley of the hollow shaft, then bring the module in from behind onto the
   **thin pad**, on the right seen from behind. Fix it with 2 x M4x16 and washers, **loosely, pushed towards the shaft**. All
   belts are tightened at the end of step 10, when every shaft has both of its bearings.

![Central bench with its bearing and the stop ring](media/build/s04_bench1_en.jpg)

2. Press the other 6707 into P18 from its flat rear face, up to the lip.
3. Slide P18 onto the hollow shaft from behind. Its boss goes **into** the pulley, and two round pins on the posts of the tower
   enter its holes. Tighten 4 x M4x16 with washers.
4. Lay a 35 mm O-ring on the bearing and screw the stop ring P21 to the end of the shaft with 4 x M3x8. Now the
   shaft cannot come out to the front.

**Check:** pull and push the shaft: no play that you can feel, 0.2 mm at most. It turns freely, and the pulley touches neither bench nor tower: there
are at least 1.4 mm all round, 0.7 mm beside the bearings. A strip of thick paper passes.

## 8. Inner shaft, motor 2 and the rear bench

![Everything that sits on the two printed shafts](media/build/shafts_en.jpg)

The robot has two printed shafts at the shoulder, one inside the other, and a printed post at the elbow. **Each pulley turns
round its own bearing**, so its belt does not bend the shaft. Each shaft has a shoulder on one side of a bearing and a screwed stop on the
other. **One steel M5 with a lock nut runs through the inner shaft and one through the post.**

![Inner shaft](media/build/s05_shaft_en.jpg)

1. Slide P06 through the hollow shaft from behind.

![Motor 2](media/build/s06_motor2_en.jpg)

2. Fit motor module 2 on the thick pad, on the left seen from behind: belt 2 over P06, 2 x M4x16 with washers, loose as in step 7.

![Rear bench, keeper, stop cap, washer and lock nut](media/build/s07_bench2_en.jpg)

3. Press a 6702 bearing into P19 from its rear face, up to the lip. Screw the keeper P20 behind it with 3 x M3x8 countersunk. Its collar
   holds the outer ring.
4. Slide P19 onto the inner shaft from behind, onto its two pins, and tighten 4 x M4x16 with washers.
5. Lay the 15 mm O-ring, the stop cap P22, the large washer and one M5 lock nut aside. They go on in this order in step 10,
   together with the long screw.

**Check:** both shafts turn independently. Holding one, the other does not follow.

![Section of the shoulder](media/build/shoulder_en.jpg)

## 9. Link 1

![Case of link 1](media/build/s08_link1_en.jpg)

1. Push an M5 lock nut into the pocket at the back of P07, behind the post, nylon ring to the rear.
2. Mount the idler on P07: M3x16 through the 623 bearing, both shims and the spacer into a nut in the groove at the
   back. Leave it loose and push it **outwards**.
3. Put the other 35 mm O-ring round the front end of the hollow shaft, against the bearing. Hold the hollow shaft by its pulley, put P07 on
   and tighten 4 x M3x10 crosswise. Now the shaft cannot go back either.

**Check:** no play along the axis, and the link still turns freely.

## 10. Link 2, elbow belt, lid and tension

![Link 2 is a wheel with two bearings](media/build/s09_link2_en.jpg)

1. Press a 6705 bearing into each side of P09, up to the step. Press only on the outer ring.

![Pulley, belt and link 2 go on together](media/build/s10_front_en.jpg)

2. Lay the tower on its back on two books, so that the arm points up and its middle stays free. Lay the 400 mm belt round P16 and round the teeth of P09. Lower both at the
   same time: P16 onto the hexagon of the inner shaft, P09 onto the post. The idler stays outside the belt.
3. Put an M5 washer of 10 mm on the M5x100 and push it through P16 and the inner shaft from the front.
4. Stand the tower up. At the rear, put on the end of the screw: the 15 mm O-ring, the stop cap P22, the large washer and the lock nut. Hold the nut with an
   8 mm socket and turn the screw with a 4 mm key. Tighten **gently, 0.3 N m**: the short end of the key and one finger. The plastic is what gives, not the screw.
   Now the inner shaft is held in both directions.
5. Lay the 25 mm O-ring on the front bearing of link 2, then the hub cap P17, and screw it down with M5x30 countersunk, as gently.
   The cap rests on the end of the post, not on the bearing.

**Check:** hold link 1 and flick link 2: it keeps turning for a moment. Pull it towards you: no play that you can feel, 0.2 mm at most.
If it turns heavily, the cap presses on the bearing: see the table at the end.

![Section of the elbow: link 2 turns on the post like a wheel](media/build/elbow_en.jpg)

![Lid with the front bearing of the inner shaft](media/build/s11_lid_en.jpg)

6. Press the second 6702 into the boss at the back of the lid P08.
7. Stretch link 2 out in line with link 1: when it is folded, the lid does not go in. Put the lid on. Its boss goes into the front pulley, and the
   bearing slides onto the short round end of that pulley. Do not force it: turn link 2 a little while you push. Tighten 4 x M3x10 countersunk. The long screw shows in the
   round hole, so you can tighten it later without taking anything off.
8. **Now tighten the belts, first both motor belts:** push motor 1 down until a tap on the belt sounds at about **280 Hz** (a
   guitar tuner app shows it), and tighten its two M4. Do the same with motor 2.
9. Set the elbow belt through the two openings of the lid: put the hex key into the idler's screw, hook a luggage scale to the
   key close to the lid, pull towards the middle with **2.8 N (0.29 kg)** and tighten the screw. Tap the belt with a thin
   stick through the other opening: it sounds at about **155 Hz**.
10. Turn both joints several full turns by hand. The belts stay in the middle of their pulleys. One turn of a joint turns its motor 3.75 times.
11. Paint a thin line across each M5 head and the plastic beside it. **Tighten both M5 again the next day,** as gently, renew the lines and check the
   sound of all three belts: plastic and belts give a little in the first hours. The lock nuts do not come loose by themselves, and the hexagon
   carries the torque even without that pressure.

**Check:** nothing touches. Link 1 falls back to hanging. Link 2 may stay where it is: the motor and the
belts hold it, and that is normal.

## 11. Base

![Tower on the base](media/build/s14_base_en.jpg)

1. Put the tower on P10 and fix it from below with 4 x M4x16 and washers. Do it now: later the electronics
   are in the way.
2. Take the contact block off the stop button. Put the head into the 22 mm hole from above, then fit the
   ring nut and the contact block from below.

![Floor and rails](media/build/s12_floor_en.jpg)

3. Screw the two brass spacers on with 2 x M3x5 from below. Do it first.
4. Screw the two rails of 500 mm across under P11 with 7 x M5x10, washers and T-nuts: four in front, three behind. Centre
   the rails: they stand out 143 mm on each side of the base. Check that every T-nut has turned in its slot.

![Crosspiece that joins the rails to an H, seen from below](media/build/s12_cross_en.jpg)

5. **Join the rails to an H.** Put two T-nuts in the lower slot of each rail, 27 mm to each side of the middle. Push the crosspiece P23 over
   both rails from below: its walls hold each rail from outside and its block fills the space between them. Start all 4 x M5x10 with washers
   from below and the 2 x M4x12 with washers from above, through the floor. Then tighten them, M5 first.

**Check:** hold one rail and try to twist the other. The three parts move as one.

## 12. Electronics

![Electronics on the floor](media/build/electronics_en.jpg)

**The mains plug stays out of the socket until step 14.**

1. Fix the relay (M4x10 with washer), the brake resistor on its spacers (2 x M3x6) and the Raspberry Pi (4 x M2.5x8). Its LAN and USB
   sockets look to the rear. Tie W13 to its bridge in the middle of the floor. **Do this before the ODrive goes in:** it covers the
   screw of the relay and the bridge.
2. Screw W1, W2 and W9 into the terminals M0, M1 and AUX of the ODrive while you can reach them. Pull at each wire. Stick the supplied
   heat sinks on. They must touch no contact. Fix the ODrive (4 x M3x8) on its tall posts: **green terminals up and towards the
   supply, capacitors down, the short side with DC + and DC − to the rear.**
3. Tie the thermal cut-out flat on the resistor with steel wire or clamp it under its spring. Glue would
   let go when it is hot.
4. Lay the fuse holder in its bed and tie it down. Put the current limiter on the head of its post, legs to the left and right of it, and
   tie the legs to the post. Its disc gets hot: it stands free, 17 mm above the plastic. Tie the red wire to the bridges of the floor.
5. Put the converter in its frame. Lay the supply on its rails, mains socket to the rear. Close both
   straps over it, with the coiled lead and the DC socket on top.
6. Fit the stacking header on the Pi and solder the wires of W11 and W12 to its free pins 4, 6, 37 and 39.
   Sleeve each. Then put the CAN board on.

## 13. Wire it

![Cables](media/build/cables_en.jpg)

![Boards on the floor](media/build/s13_boards_en.jpg)

Follow the table and the order in [wiring.md](wiring.md). Lay the tower with its base on its back on a
towel, and the floor beside it like an open book. Motors are plugged in at their bullet plugs, and
encoders at their boards, last.

**Check before any power, with a multimeter:**

| Between | Must read |
| --- | --- |
| DC + and DC − of the ODrive | No short. The value climbs while the capacitors charge |
| Fuse output and relay 86, button released, resistor cold | Below 1 ohm |
| The same, button pressed | Open |
| Pi pins 37 and 39, button released / pressed | Open / below 1 ohm |
| J3 pins 3 and 4 | About 60 ohm |
| Any phase and the brass, screws or 0 V | Open |

Close the floor with 4 x M4x12 countersunk. No cable may be pinched. Then lower the rear cover from
above, between tower and stop button, and fix it with 4 x M3x10 countersunk. It only covers: no shaft leans on it, so you can
take it off at any time to look at the belts.

## 14. First power, motors still unplugged

1. Everybody away from the arm. Press the stop button, plug in the mains lead: the Pi starts, the ODrive
   stays off.
2. Release the button: the relay clicks and the ODrive's lamp comes on. Press it: it goes off.

If something smells, smokes or gets hot, pull the plug first and think afterwards.

## 15. Put the feet on the rails

![Feet with rubber](media/build/s15_feet_en.jpg)

1. Stick a rubber foot of 20.6 mm into the pocket of each printed foot. Wipe the plastic with alcohol first and press for
   30 seconds.
2. Push one M5 T-nut into the **upper** slot and one into the **inner side** slot at each end of the rails.
3. Push each foot onto its end up to the stop. The legs point outwards: the front ones forwards, the rear ones backwards.
   P14 and P15 are mirror images: if a leg points to the base, use it at another end.
4. Fix each foot with 2 x M5x10 and washers, one from above and one from the side without the leg. Check that the T-nuts have turned.
5. Stand it on a dry, level table. It must not rock. If it does, loosen the screws of one rail, let it settle and tighten.
6. Hook the luggage scale to the top of the tower and pull slowly: at **1 kg** to the front, to the back and to both sides
   no foot may lift or slide. Hold the robot with the other hand.
7. Turn both links a full circle by hand. They must not come near anything on the table.

**What it withstands.** With the arm up, the calculated pull at the tip that tips it over is 9.4 N (0.95 kg) to the front,
11.5 N to the back and 18.1 N to the side. Its own fastest motion stays about 3 times below that. It withstands its own motion
and a light bump, not a person who leans on it or pulls it. Where someone could catch on it, fix the rails to the table.
To carry it, lift it by the rails, or take off the eight screws of the feet.

**Nothing stands between the arm and you.** This version has no screen. Wear safety glasses, stand behind the
robot beside the stop button, and keep everybody 2.5 m away in front and at the sides. A broken link would fly
sideways or up.

## 16. First movement and position test

Nothing moves without a yes from the person beside it. Read [safety.md](safety.md), then go on with [bring-up.md](bring-up.md): it prepares the
Raspberry Pi and the ODrive, finds the zeros and ends with the position test with PID. The Spanish guide has these stages as its steps 16 to 22.

## If something does not fit

| What you see | Likely cause |
| --- | --- |
| Link 1 has play along the axis | An O-ring at P07 or P21 is missing, or a bearing not fully in its seat |
| The motor turns the link in jumps | Belt too loose, or a pulley screw is loose |
| The elbow belt stays loose with the idler at its inner end | Belt longer than 400 mm, or the printed centre distance is short. Measure it: 139.7 mm |
| The elbow belt is tight with the idler at its outer end | The printed centre distance is long. Scale the print or enlarge the slot |
| Link 2 has play when you turn it | The elbow belt or the M5x100 is loose, or the hexagon of P16 is too wide: change `FIT` and print P16 again |
| A shaft turns heavily | The bearing went in crooked, a shaft is too thick, or plastic touches both rings. Loosen its stop (P17, P21 or P22): if it then turns freely, the O-ring gap is too small. Take 0.2 mm off the face of that stop, or of the rim of P17, with sandpaper on a flat table |
| A shaft moves along its axis by more than 0.2 mm | The O-ring is missing, or its gap is too wide: put a second O-ring or a thin paper ring under it |
| Encoder jumps | Magnet not magnetised across its diameter, more than 1.6 mm of air to the cap, or the cable lies on the phases |

Write down what did not fit, so that the design or the step gets corrected.
