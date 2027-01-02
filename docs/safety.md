# Safety

A laboratory design, not a certified machine. It has never run: all times below are simulated. Have a qualified person check it
before first use.

## What can hurt

- **Moving links.** They sweep about 250 mm in radius and can trap fingers. The model gives 4 m/s with both links
  aligned at 16 rad/s. Faults can exceed that speed threshold.
- **A broken link** can eject fragments. No impact, containment or exclusion distance has been validated.
- **Tipping over.** A pull at the tip of the raised arm of 9.4 N to the front, 11.5 N to the back or 18.1 N to the side tips it. Nobody
  may lean on it. Use a dry, level table, check the screws of feet and crosspiece before each session, and fix the rails where someone could catch on it.
- **After a stop the arm falls.** Stopping means no torque, not a brake. To end a normal run, use **Lower and switch
  off**.
- **Printed parts can break.** Loads are [calculated](strength.md), not tested. After a crash, replace link 2.
- **Heat.** The motors sit beside plastic that softens at about 70 °C, and the brake resistor can burn you.
- **Mains.** The supply is a closed desktop supply. Never open it.

## Protection layers and shared failure modes

| Layer | Intended response | Independent of the Pi in the design |
| --- | --- | --- |
| 1. Stop button cuts the 24 V of the ODrive through a relay | Someone presses it, its wire breaks, or the brake resistor passes 80 °C | Yes |
| 2. ODrive limits: 5 A, 10 turn/s, 18 to 28 V, 20 ms watchdog, motor temperature | A limit is passed or commands stop | Yes |
| 3. Supervisor on the Pi | Any check below fails | No |
| 4. Second contact of the stop button | Tells the Pi, which then stops both motors | No |

Layers 3 and 4 share the Pi. Loss of a normally open signal wire can go unnoticed. A welded relay contact
can keep the bus supplied even with the coil off. A stop does not isolate stored energy. See the
[digital audit](es/auditoria-fisica.md) for unresolved risks and evidence.

## Limits of the supervisor

| Quantity | Limit | Why |
| --- | --- | --- |
| Torque at each link | 0.40 N·m, at most 40 N·m/s | Configured motor current limit of 5 A. The gravity term for link 1 at level is 0.203 N·m |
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

[ROS 2](ros2.md) cannot start the real motors, clear a fault or replace the open operator screen. It can move links that already run, and stop.

A fault stays until the operator clears it. Clearing never starts the motors. It cannot be cleared while the stop button
is pressed.

## Faults and what stops them

Simulation of firmware 0.5.1 in torque mode, baseline `14f6305`. Reproduce with
`./build/tests/fault_injection`. For timed stops the test takes separate maxima over eight seeds and
injection times. "Moved" is the larger absolute angle change of the two links at disarming, even when
the other link is blocked. It does not include subsequent falling motion.

| Fault | Noticed by | Motors off after | Moved | Test |
| --- | --- | --- | --- | --- |
| Encoder unplugged | ODrive | 20 ms | 6° | S1 |
| Encoder data shorted to ground | ODrive and supervisor | 16 ms | 5° | S2 |
| Encoder frozen but answering | Supervisor, ten equal readings | 48 ms | 17° | S3 |
| Link 1 blocked | Supervisor, distance from target | 208 ms | 68° | S4.1 |
| Link 2 blocked | Same | 128 ms | 23° | S4.2 |
| CAN cable unplugged | ODrive watchdog and supervisor | 20 ms | 6° | C1 |
| Drive restarts | Drive forgets its state | At once | 0° | C5, C6 |
| Heartbeat lost | Supervisor | 40 ms | 11° | C7 |
| Stop message lost | ODrive watchdog | 20 ms | 6° | C8 |
| Control program crashes | ODrive watchdog | 20 ms | 6° | P1 |
| Control loop stalls for 16 ms | Supervisor and watchdog | 20 ms | 6° | P2 |
| Controller returns an invalid number | Supervisor | 4 ms | 1° | P4 |
| Controller demands full torque | Supervisor, speed or distance from target | 116 ms | 64° | P5 |
| Supply 5 V too high, 5 V too low | ODrive, supervisor | 4 ms, 24 ms | 1°, 7° | E4, E6 |
| Stop button | Relay and supervisor | 4 ms | 1° | E1 |
| Stop button with a dead Pi | Relay | 16 ms | 5° | E2 |

The no-false-stop cases each accumulate eight 10 s trials, including the case with 0.5 % CAN loss.
The [test source](../tests/fault_injection.cpp) runs both firmware models with torque and position
commands. The measured peak in the drive-only scenario L1 was 17.5 rad/s. In the separate L2 runaway
test with tracking protection disabled, the sampled peak up to fault was 16.3 rad/s in torque mode
and 21.5 rad/s in position mode. The latter remains below that test's 23.2 rad/s acceptance threshold.
None of these peaks bounds physical motion. S6 and P3 pass when they reproduce a hazard.

## Risks that remain

| Risk | What to do |
| --- | --- |
| **A belt that slips, or a screw that comes loose, is not noticed while running** (test S6): the angles are wrong until the next start | Set the tension as the building guide says, and tighten both M5 screws gently again after a day. Look at the marks over belts, pulleys and shafts before each run |
| Another program on the CAN bus or USB keeps the drive's watchdog fed after a crash (test P3) | Close `odrivetool` before you start the program |
| A blocked link can still be pushed at up to 0.40 N·m. The longest simulated delays in S4 were 208 ms for link 1 and 128 ms for link 2. Physical stopping time is unknown | Keep hands and objects out |
| The relay contact welds | Press the button before each session: the lamp of the ODrive must go out |
| The board is a clone with unknown parts | Stay at 5 A, and watch its temperature |
| The CAN board is not isolated, so motor and computer share their ground | Follow the wiring exactly. Do not add other ground wires |
| Ten equal readings count as a frozen encoder | Relies on sensor noise. Confirm with `--monitor` |
