# Build the double pendulum

Step by step, from an empty table to the first cautious movement. Spanish version:
[es/construir.md](es/construir.md).

> **Nobody has built this yet.** Every fit, screw and path was checked in the 3D model, and every load
> was calculated. Have someone qualified check the design, the wiring and the mount before you use it.

![All parts in their order](media/build/exploded_en.jpg)

You need: a printer of 220 x 220 x 250 mm, a soldering iron with a tip for inserts, hex keys 1.3 to
3 mm, a caliper, a multimeter, a luggage scale, safety glasses and epoxy. **Nothing has to be
sawn, filed or drilled:** every part is printed or bought in its final size. Allow about a week of printing and two days
of work. The parts have the numbers of the [parts
list](../hardware/parts.csv). In the pictures, new parts have colours and earlier ones are grey.

## 1. Buy and measure

Order from the [parts list](../hardware/parts.csv). Measure these before you print, because prints
depend on them:

| Part | Measure | The model uses | If it differs |
| --- | --- | --- | --- |
| Motor | Both hole circles of the base, and the four holes in the bell | 16 and 19 mm; 12 mm | `MOTOR` in `hardware/cad/params.py` |
| Motor | Depth of the threads. Feel it with a toothpick | 3 mm of screw goes in | More or fewer washers. **A longer screw destroys the winding** |
| Motor | Length from base to bell face | 21.3 mm | `MOTOR["face"]` |
| Encoder board | Outline; the chip sits in the middle and says AS5048**A** | Disc of 17.0 mm with flat sides 14.0 mm apart; chip within 0.25 mm of the middle between the two holes | `AS5048` |
| Magnet | Diameter, thickness | 6.0 x 2.5 mm | `MAG` |
| 60-tooth pulley | Flange, height | 44 mm at most, 16 mm | `PULLEY60` |
| Shafts | Diameter and length. Each slides through a 688 bearing without force | 8.0 mm over the corners, 7.0 mm across the flats; 112 and 40 mm | `REX`. With a plain round rod the set screws hold by friction alone |
| Metal hubs (flange couplings for an 8 mm shaft) | Weight: about 10 g in aluminium, 28 g in steel. **Use an aluminium one for link 2.** Flange, round hub, height, holes. Try an M4 screw in a hole: is it plain or threaded? | 32 mm; 16 mm; 13 mm, 3 of them flange; four holes of 4 mm on a circle of 24 mm | `HUB` |
| ODrive | Outline, four holes, height | 140.5 x 51.5 mm; 135.5 x 43.5 mm apart | `ODRIVE_HOLES` in `parts.py` |
| Supply | Size; plus is in the middle of the plug | 167 x 67 x 35 mm | `PSU` |

After a change, generate everything again as [hardware/README.md](../hardware/README.md) explains.

## 2. Print the test piece

Print `P00_test_piece.stl` in the PETG and with the settings of the real parts.

- A 688 bearing goes into the 16.0 or the 16.1 mm seat with the thumb and does not fall out. The parts
  use 16.05 mm.
- A 6705 bearing goes into the 32.05 mm seat in the same way.
- Melt in one M3 and one M4 insert. Hang 25 kg on neither, but pull hard by a screw: they must hold.
- The round part of a metal hub slides into the 16.3 mm hole by hand. If not, change `HUB["hub_d"]`.
- Your encoder board drops into the round pocket with two flat sides and does not move sideways by more than 0.2 mm. If it
  does not fit, measure it and change `AS5048`: this is the part whose size comes from a photo.

If a fit is wrong, change `FIT`, `INSERT3` or `INSERT4` in `params.py` and print the piece again.

## 3. Print the parts

All parts in PETG, 0.2 mm layers, 0.4 mm nozzle. The files already lie on the right side.

| File | Pieces | Walls, infill | Supports | About |
| --- | --- | --- | --- | --- |
| P01 tower | 1 | 5, 30 % | under the pads and ears | 440 g |
| P02 rear cover | 1 | 3, 20 % | none | 80 g |
| P03 motor cradle | 2 | 6, 100 % | yes | 48 g each |
| P04 pulley, 32 teeth | 2 | 4, 100 % | none; 0.12 mm layers | 6 g each |
| P05 quill with 120 teeth | 1 | 6, 100 % | inside the pulley | 60 g |
| P06 pulley, 120 teeth | 1 | 6, 100 % | none | 33 g |
| P07 case of link 1 | 1 | 6, 100 % | under the bearing seat | 107 g |
| P08 lid of link 1 | 1 | 6, 100 % | under the two bosses | 32 g |
| P09 link 2 | 1 | 6, 100 % | none | 25 g |
| P10 base housing | 1 | 4, 20 % | in the openings | 450 g |
| P11 floor | 1 | 4, 30 % | none | 230 g |
| P12 magnet cap | 2 | 4, 100 % | none; 0.12 mm layers | 1 g each |
| P13 encoder clip | 2 | 4, 100 % | none | 1 g each |
| P14 foot on the rail | 2 | 5, 40 % | none | 60 g each |
| P15 foot on the rail, mirrored | 2 | 5, 40 % | none | 60 g each |

- Fifteen designs, 21 pieces, about 1.9 kg without supports. Buy 3 kg. The base fills a 220 mm bed, so print it without a brim.
- **The arm must be solid** (P05 to P09): its weight is in the control program and its strength was
  calculated for solid parts.
- Remove every thread of plastic from the pulley teeth. Try a belt on each pulley: it lies flat all
  round.

## 4. Prepare

1. Melt in the inserts, straight and level with the surface: **M3:** four in the rear edge of P01, four
   in the end of P05, four in the posts of P07, two in the encoder arm of each P03, four on the drive's posts of P11. **M4:** four in the
   pads inside P01, four in its feet, four in the corners of P10, one in the relay's post of P11.
2. Leave the small clip on the 112 mm shaft: it is a stop, so nothing is measured. **Take the clip off the 40 mm shaft** with
   a small screwdriver and keep it, it goes back on in step 10. Slide each shaft through a 688 bearing: it must pass without a
   hammer. Try an M4 screw by hand in the ends of the 40 mm shaft. The maker says the ends are threaded but gives no size:
   never force it, measure it.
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
6. Drop the encoder board from behind into the pocket of the arm, chip towards the magnet and its row of pads down. The
   pocket has the shape of the board, round with two flat sides, and holds it by its edge. Its two holes stay empty.
7. Lay the clip P13 over it and fix it with 2 x M3x8 button. Stop when the clip touches the arm. Lead the cable
   through the groove and tie it with two cable ties: the ties take every pull, not the solder.
8. Glue the thermistor to the fixed part of the motor, away from the bell.

**Check:** about 1.1 mm of air between chip and cap (0.8 to 1.6 mm is good; a strip of three bank cards is too
thick, one fits). The board does not move when you push it with a finger. The bell turns freely. No screw end touches
copper: more than 1 megaohm between any phase and the screws. **Magnet:** when the epoxy has cured, and before the board goes
in, hold the motor still and turn another magnet in front of the cap. The magnet in the cap must not move.

## 6. Tower and quill

![Bearings and quill from behind](media/build/s02_quill_en.jpg)

1. Press a 6705 bearing into each end of the shoulder tube of P01. The front one stands 1.5 mm out.
   Press only on the outer ring.
2. Press a 688 bearing into the pulley side of P05.
3. Slide P05 through both bearings from behind.

**Check:** the quill turns freely and falls out again by its own weight when tilted. If it is tight, sand
the tube lightly.

## 7. Motor 1

![Motor 1 from behind](media/build/s03_motor1_en.jpg)

1. Lay the free end of belt 1 over the pulley of the quill, then bring the module in from behind onto the
   **thin pad**, on the right seen from behind.
2. Fix it loosely with 2 x M4x16 and washers.
3. Push the motor down until a tap on the belt sounds at about **280 Hz** (a guitar tuner app shows it),
   and tighten.

**Check:** turn the quill one full turn. The belt stays in the middle of both pulleys. One turn of the
quill turns the motor 3.75 times.

## 8. Inner shaft and motor 2

![Each metal hub is screwed to its shaft and to its printed part](media/build/hubs_en.jpg)

Both joints are made the same way: a bought metal hub is **screwed to the shaft** with two set screws, steel on steel, and
the printed part is **screwed to the flange** with four M4.

1. On the bench, slide a metal hub onto the 112 mm shaft from the long end, round part first, **until it stops at the clip**.
2. Turn the hub until one set screw stands over a **flat** of the shaft. Put threadlocker on it and tighten it firmly, then
   the second one.
3. Slide P06 on from the same end. The flange drops into the round recess of P06. Put 4 x M4x10 button through from the
   other side, with an M4 nut on the flange each, and tighten crosswise. The heads lie below the surface. If the holes of your
   hub are threaded, leave the nuts out.
4. Push a 1 mm shim on.

![Inner shaft](media/build/s04_shaft_en.jpg)

5. Slide the shaft through the quill from behind, until P06 and its shim touch the bearing.

![Motor 2](media/build/s05_motor2_en.jpg)

6. Fit motor module 2 on the thick pad, on the left seen from behind, as in step 7: belt 2 over P06, 2 x M4x16, tension 280 Hz.

**Check:** quill and shaft turn independently. Holding one, the other does not follow.

## 9. Link 1

![Case of link 1](media/build/s06_link1_en.jpg)

1. Press a 688 bearing into the lower seat of P07.
2. Mount the idler on P07: M3x16 through the 623 bearing, shim and spacer into a nut in the groove at the
   back. Leave it loose and push it **outwards**.
3. Put the O-ring round the end of the quill, against the bearing. Hold the quill from behind, put P07 on
   and tighten 4 x M3x10 crosswise. The O-ring presses the quill gently forward.

**Check:** no play along the axis, and the link still turns freely.

## 10. Link 2, lid and elbow belt

This half of the arm is built **on the bench**, where you reach every screw, and then goes on as one piece.

![Link 2 on its metal hub and shaft](media/build/s07_link2_en.jpg)

1. Lay the second metal hub on the table, **flange down**. Put the 40 mm shaft in from above, the end **without** the groove
   first, **until it touches the table**: that is its place, level with the flange. Turn the hub until a set screw stands over
   a flat, put threadlocker on both set screws and tighten them, the one on the flat first.
2. Put the 12 mm washer and M4x8 with threadlocker into the end of the shaft and tighten. Now the hub cannot come off, even
   if both set screws loosen.
3. Slide P09 over the shaft from the other end, its flat front towards the flange, and over the round part of the hub.
   Put 4 x M4x12 button through flange and link into M4 nuts in the pockets at the back. Tighten crosswise. If the holes of
   your hub are threaded, put M4x8 cap screws in from the back instead, without nuts: their heads fit the same pockets.

![Lid, pulleys, belt and clip](media/build/s08_lid_en.jpg)

4. Press two 688 bearings into P08. Put a 1 mm and a 0.5 mm shim on the short shaft and push the shaft through the
   lower bearing from the front, until the shims touch it.
5. Lay everything on link 2, the inside of the lid up. Put one 0.5 mm shim on each bearing. Lay the 400 mm belt round both
   60-tooth pulleys and lower them, hubs down: one over the short shaft, the other over the upper bearing.
6. **Snap the clip back into the groove** of the short shaft, behind the pulley. Press the pulley against the clip, turn it
   until a set screw stands over a flat and tighten both set screws with threadlocker.

**Check:** the short shaft turns freely in the lid and has no play along its axis that you can feel.

![Lid with link 2 onto link 1](media/build/s09_front_en.jpg)

7. Lay the tower on its back, so that the arm points up. Put the 0.5 mm shim on the long shaft. Hold the upper pulley with two
   fingers through the belt and lower the whole piece: the long shaft goes through pulley, shim and lid, the short one into the
   bearing of P07. Tighten 4 x M3x10 countersunk.
8. Through the 3.4 mm hole at the top of the case, tighten the set screws of the upper pulley, one over a **flat** of the
   shaft first. Use threadlocker.
9. Set the belt through the two openings of the lid: put the hex key into the idler's screw, hook a luggage scale to the
   key close to the lid, pull towards the middle with **2.8 N (0.29 kg)** and tighten the screw. Tap the belt with a thin
   stick through the other opening: it sounds at about **155 Hz**.

![Section of the elbow: a stack of metal from the clip to the end screw](media/build/stops_en.jpg)

10. Turn both joints several full turns by hand.
11. Paint a thin line across each pair: shaft and hub at P06, end screw and hub at link 2. If a line ever breaks, a screw is loose: tighten it and set the zeros again.
12. **Tighten the eight M4 screws of P06 and link 2 again the next day,** and check the sound of all three belts. Plastic and
    belts give a little in the first hours. The set screws press steel on steel and do not have that problem.

**Check:** nothing touches. Link 1 falls back to hanging. Link 2 may stay where it is: the friction of the
belts holds it, and that is normal.

## 11. Base

![Tower on the base](media/build/s12_base_en.jpg)

1. Put the tower on P10 and fix it from below with 4 x M4x16 and washers. Do it now: later the electronics
   are in the way.
2. Take the contact block off the stop button. Put the head into the 22 mm hole from above, then fit the
   ring nut and the contact block from below.

![Floor and rails](media/build/s10_floor_en.jpg)

3. Screw the two brass spacers on with 2 x M3x5 from below. Do it first.
4. Screw the two rails of 500 mm across under P11 with 7 x M5x10, washers and T-nuts: four in front, three behind. Centre
   the rails: they stand out 143 mm on each side of the base. Check that every T-nut has turned in its slot.

## 12. Electronics

![Electronics on the floor](media/build/electronics_en.jpg)

**The mains plug stays out of the socket until step 14.**

1. Fix the ODrive (4 x M3x8), the Raspberry Pi (4 x M2.5x8), the relay (M4x10 with washer) and the brake
   resistor on its spacers (2 x M3x6).
2. Tie the thermal cut-out flat on the resistor with steel wire or clamp it under its spring. Glue would
   let go when it is hot.
3. Put the converter in its frame. Lay the supply on its rails, mains socket to the rear. Close both
   straps over it, with the coiled lead and the DC socket on top.
4. Fit the stacking header on the Pi and solder the wires of W11 and W12 to its free pins 4, 6, 37 and 39.
   Sleeve each. Then put the CAN board on.

## 13. Wire it

![Cables](media/build/cables_en.jpg)

Follow the table and the order in [wiring.md](wiring.md). Lay the tower with its base on its back on a
towel, and the floor beside it like an open book. Motors and encoders are plugged in last, before the
floor is closed.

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
above, between tower and stop button, and fix it with 4 x M3x10 countersunk.

## 14. First power, motors still unplugged at the ODrive

1. Everybody away from the arm. Press the stop button, plug in the mains lead: the Pi starts, the ODrive
   stays off.
2. Release the button: the relay clicks and the ODrive's lamp comes on. Press it: it goes off.

If something smells, smokes or gets hot, pull the plug first and think afterwards.

## 15. Put the feet on the rails

![Feet with rubber](media/build/s14_feet_en.jpg)

1. Stick a rubber foot of 20.6 mm into the pocket of each printed foot. Wipe the plastic with alcohol first and press for
   30 seconds.
2. Push one M5 T-nut into the **upper** slot at each end of the rails.
3. Push each foot onto its end up to the stop. The legs point outwards: the front ones forwards, the rear ones backwards.
   P14 and P15 are mirror images: if a leg points to the base, use it at another end.
4. Fix each foot from above with 1 x M5x10 and a washer. Check that the T-nut has turned.
5. Stand it on a dry, level table. It must not rock. If it does, loosen the screws of one rail, let it settle and tighten.
6. Hook the luggage scale to the top of the tower and pull slowly: at **1 kg** to the front, to the back and to both sides
   no foot may lift or slide. Hold the robot with the other hand.
7. Turn both links a full circle by hand. They must not come near anything on the table.

**What it withstands.** With the arm up, the calculated pull at the tip that tips it over is 8.5 N (0.9 kg) to the front,
10.5 N to the back and 16.4 N to the side. Its own fastest motion stays 2.7 times below that. It withstands its own motion
and a light bump, not a person who leans on it or pulls it. Where someone could catch on it, fix the rails to the table.
To carry it, lift it by the rails, or take off the four screws of the feet.

**Nothing stands between the arm and you.** This version has no screen. Wear safety glasses, stand behind the
robot beside the stop button, and keep everybody 2.5 m away in front and at the sides. A broken link would fly
sideways or up.

## 16. First movement

Nothing moves without a yes from the person beside it. Go on with [bring-up.md](bring-up.md) and
[safety.md](safety.md): they set the drive's limits, find the zeros and start slowly.

## If something does not fit

| What you see | Likely cause |
| --- | --- |
| Link 1 has play along the axis | O-ring missing, or a bearing not fully in its seat |
| The motor turns the link in jumps | Belt too loose, or a pulley screw is loose |
| The elbow belt stays loose with the idler at its inner end | Belt longer than 400 mm, or the printed centre distance is short. Measure it: 139.7 mm |
| The elbow belt is tight with the idler at its outer end | The printed centre distance is long. Scale the print or enlarge the slot |
| Link 2 has play when you turn it | A set screw is loose, of its metal hub or of a 60-tooth pulley |
| Encoder jumps | Magnet not magnetised across its diameter, more than 1.6 mm of air to the cap, or the cable lies on the phases |

Write down what did not fit, so that the design or the step gets corrected.
