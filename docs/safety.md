# Safety

This is a laboratory design, not a certified safety function, and it has never run on hardware. All times below are
simulated. Have a qualified person check the design, the wiring and the mount before first use.

## What can hurt

- **The links** sweep a circle of 250 mm radius, and their tip can reach 4 m/s. Two links that turn opposite ways can
  trap fingers between them and against the tower. Keep hands, hair and cables 0.5 m away.
- **A broken link flies in the plane of the arm:** to the sides and up. From a tip at 4 m/s it can land
  about 2.3 m away. Wear safety glasses, keep the space at both sides clear for 2.5 m, and stand behind the robot, where
  you also reach the stop button without crossing the path of the arm.
- **There is no screen.** Its owner chose a version without one, so distance, safety glasses and the stop button are the
  only protection. Keep everybody 2.5 m away in front as well. Where children or visitors can come near, add an enclosure.
- **The robot can tip over.** Calculated for a pull at the tip of the raised arm: 9.3 N to the front, 11.4 N to the back,
  17.9 N to the side. Its own motion stays 3 times below that, but a person who leans on it or a cable that catches
  passes it. Stand it on a dry, level table, check the screws of its four feet and of the crosspiece before each session, and fix the rails to
  the table where someone could catch on it.
- **After a stop the arm falls.** Stopping means no torque, not a brake. To end a normal run, use **Lower and switch
  off**.
- **A printed part can break.** The loads are calculated in [strength.md](strength.md), not tested. After a crash,
  replace link 2.
- **Heat.** A motor at 5 A makes about 5 W of heat beside plastic that softens at about 70 °C. The brake resistor can
  burn you if braking never ends; a thermal cut-out at 80 °C is meant to switch the ODrive off.
- **Mains.** The supply is a closed desktop supply. Never open it.

## Four independent layers

| Layer | Stops the motors when | Works if the Pi is dead |
| --- | --- | --- |
| 1. Stop button cuts the 24 V of the ODrive through a relay | Someone presses it, its wire breaks, or the brake resistor passes 80 °C | Yes |
| 2. ODrive limits: 5 A, 10 turn/s, 18 to 28 V, 20 ms watchdog, motor temperature | A limit is passed or commands stop | Yes |
| 3. Supervisor on the Pi | Any check below fails | No |
| 4. Second contact of the stop button | Tells the Pi, which then stops both motors | No |

The first is the one that counts. The relay is a car relay, not a safety relay: if its contact welds, only layers 2 to
4 remain. Test the button before each session.

## Limits of the supervisor

| Quantity | Limit | Why |
| --- | --- | --- |
| Torque at each link | 0.40 N·m, at most 40 N·m/s | 5 A in the motor. Holding link 1 level takes 0.24 N·m |
| Speed of each link | 16 rad/s | Normal motion stays at 6 rad/s |
| Distance of a link from its target | 34° | Finds a blocked link or a controller that has gone wrong |
| Supply | 20 to 27 V | Inside the drive's own limits |
| Cycle gap | 12 ms | Three missed cycles |
| Operator screen | 1.5 s of silence | A closed browser stops the motors |

## Starting

The motors start only after a person presses **Start motors**, and only if no fault is present and both links are slower
than 0.5 rad/s.

The encoders sit on the motors. A link that hangs can belong to four motor angles, 24° apart at the link. So after every
start of the program, or a loss of the drive, a person hangs both links straight and confirms it. The nearest of the four
is taken, and more than 6° is refused. **A wrong confirmation, such as a link hanging 24° off, gives wrong angles.** Look
from the front before you press.

A fault stays until the operator clears it. Clearing never starts the motors. It cannot be cleared while the stop button
is pressed.

## Faults and what stops them

Simulated with firmware 0.5.1. "Moved" is how far a link went before the motors were off. After that it falls. Reproduce the table with
`./build/tests/fault_injection`.

| Fault | Noticed by | Motors off after | Moved | Test |
| --- | --- | --- | --- | --- |
| Encoder unplugged | ODrive | 20 ms | 6° | S1 |
| Encoder data shorted to ground | ODrive and supervisor | 48 ms | 12° | S2 |
| Encoder frozen but answering | Supervisor, ten equal readings | 48 ms | 17° | S3 |
| Link 1 blocked | Supervisor, distance from target | 208 ms | 70° behind | S4 |
| Link 2 blocked | Same | 128 ms | 23° | S4 |
| CAN cable unplugged | ODrive watchdog and supervisor | 20 ms | 6° | C1 |
| Drive restarts | Drive forgets its state | At once | 0° | C5, C6 |
| Heartbeat lost | Supervisor | 40 ms | 11° | C7 |
| Stop message lost | ODrive watchdog | 20 ms | 6° | C8 |
| Control program crashes | ODrive watchdog | 20 ms | 6° | P1 |
| Control loop stalls for 16 ms | Supervisor and watchdog | 20 ms | 6° | P2 |
| Controller returns an invalid number | Supervisor | 4 ms | 1° | P4 |
| Controller demands full torque | Supervisor, distance from target | 120 ms | 62° | P5 |
| Overspeed | Supervisor at 16 rad/s | 17.5 rad/s | | L2 |
| Supply 5 V too high, 5 V too low | ODrive, supervisor | 4 ms, 24 ms | 7° | E4, E6 |
| Stop button | Relay and supervisor | 4 ms | 1° | E1 |
| Stop button with a dead Pi | Relay | 16 ms | 5° | E2 |

The tests also show 80 s without a false stop, 80 s with 0.5 % of all CAN messages lost, and that the drive alone holds the
links below 17.7 rad/s. All cases run for both firmware versions, and with torque and with position commands.

## Risks that remain

| Risk | What to do |
| --- | --- |
| **A belt that slips, or a screw that comes loose, is not noticed while running** (test S6): the angles are wrong until the next start | Set the tension as the building guide says, and tighten both M5 screws gently again after a day. Look at the marks over belts, pulleys and shafts before each run |
| Another program on the CAN bus or USB keeps the drive's watchdog fed after a crash (test P3) | Close `odrivetool` before you start the program |
| A blocked link is pushed with up to 0.40 N·m for 0.2 s | Keep hands and objects out |
| The relay contact welds | Press the button before each session: the lamp of the ODrive must go out |
| The board is a clone with unknown parts | Stay at 5 A, and watch its temperature |
| The CAN board is not isolated, so motor and computer share their ground | Follow the wiring exactly. Do not add other ground wires |
| Ten equal readings count as a frozen encoder | Relies on sensor noise. Confirm with `--monitor` |
| The simulator leaves out heat, cogging, belt stretch and flexing plastic | The bring-up tests them in small steps |

## Audit of this version

| Check | Result |
| --- | --- |
| Can anything reach the motors without the supervisor? | No. `MotorDrive::send()` is called with the supervisor's decision, or with a stop when the program ends |
| Age of an encoder reading | **Found and corrected:** readings were stamped when the program read them, up to 4 ms late, so a late angle looked fresh. The time now comes from the kernel |
| Speed and position commands | Limited by the supervisor to 34° from the reference, 16 rad/s and the torque limit. A change of mode while the motors run stops them |
| Units and signs at the CAN boundary | Tested with known messages and both mounting directions |
| Memory in the controllers during a cycle | None: a test fails otherwise |
| Agreement between 3D model, C++ model and the simulators | Accelerations within 1 %, motion within 0.2° |
| Wiring against pin tables and software settings | Tested by `hardware/electrical/test_wiring.py` |
| Control from another computer or web page | The server listens on this computer only and refuses foreign host names and requests without its own header |
