# Safety

This is a laboratory design, not a certified safety function, and it has never run on hardware. All
times below are simulated. Have a qualified person check the wiring and the guard before first use.

## What can hurt

- **The links** reach 350 mm, and the lower one can whip round much faster than the motor turns.
  The elbow can trap fingers against the table edge and the box. Keep a screen around a circle of
  400 mm radius and stay out of its plane. The stop button is on the right side of the box, so reach
  it from behind that plane, never across it.
- **After a stop the links fall.** Stopping means no torque, not a brake. To end a normal run, use
  **Lower the links**. The motor then brings them down and stops.
- **The shoulder cable can wind up.** It has room for 540° each way. The software stops the motor at
  330°, but it cannot stop links that are already falling. In simulated power cuts during swing-up
  and balance, the shoulder turned up to 498°, so the reserve is small. A plug in the cable drum is
  meant to pull apart before the wires tear, and the lost elbow signal then stops the motor.
  **Do not run the links until the plug is fitted and has passed the tests in
  [bring-up.md](bring-up.md).** After a fall that parts it, unwind the cable and refit the plug
  before you confirm the cable.
- **The motor without the links** could reach about 8600 rpm at 24 V. Only the drive limits prevent it.
- **The motor gets hot.** At 5 A it turns about 5 W into heat next to a plastic mount that softens
  at 70 to 80 °C.

## Four independent layers

| Layer | Stops the motor when | Works if the Pi is dead |
| --- | --- | --- |
| 1. Stop button cuts the 24 V supply through a contactor | Someone presses it, or its wire breaks | Yes |
| 2. The same button is wired to the ODrive | Same | Yes |
| 3. ODrive limits: 5 A, 4 turn/s, 18 to 25.68 V, 20 ms watchdog | A limit is passed or commands stop | Yes |
| 4. Supervisor on the Pi | Any check below fails | No |

The button needs three contacts, one each for the contactor, the ODrive and the Pi. The first is the
one that counts.

## Limits of the supervisor

| Quantity | Limit | Why |
| --- | --- | --- |
| Torque | 0.10 N·m, at most 10 N·m/s | Under 5 A; about what holds the upper link level |
| Shoulder speed | 22 rad/s | The planned swing-up reaches 14.4 rad/s |
| Elbow speed | 60 rad/s | The planned swing-up reaches 33 rad/s |
| Shoulder travel | 330° each way from hanging | The cable ends at 540°. The rest is for falls without power |
| Average angle of the balanced lower link | 3° | Nothing drives the elbow, so the link is upright on average unless an encoder is wrong |
| Angle window | Both links upright ±30° by default on the real rig | A failed balance ends early. Swing-up needs `--window full` |
| Supply | 20 to 25.5 V | Inside the drive's own limits |
| Cycle gap | 6 ms | Three missed cycles |
| Operator screen | 1.5 s of silence | A closed browser stops the motor |

## Starting

The motor starts only after a person presses **Start motor**, and only if:

- no fault is present and both joints are slower than 1 rad/s,
- since the last run, both links have hung still for one second, the shoulder within 8° of zero and
  the lower link within 3° of vertical. The lower link works as a plumb line: it finds a slip of
  either magnet or of the upper link,
- a person has looked at the shoulder cable and confirmed that it is unwound. This is asked after
  every start of the program, and whenever no shoulder angle arrived for 0.1 s, because a full turn
  looks like none to the encoder.

A fault stays until the operator clears it. Clearing never starts the motor. It cannot be cleared
while the stop button is pressed.

## Faults and what stops them

Simulated with firmware 0.5.1. The worst of eight runs counts. Reproduce the table with
`./build/tests/fault_injection`.

| Fault | Noticed by | Motor off after | Test |
| --- | --- | --- | --- |
| Shoulder encoder unplugged | ODrive | 6 ms | S1 |
| Shoulder encoder data shorted to ground | ODrive overspeed | 2 ms | S2 |
| Shoulder encoder frozen but answering | Supervisor, ten equal readings | 24 ms | S3 |
| Shoulder magnet slips 10° at once | ODrive overspeed | 2 ms | S4 |
| Elbow encoder unplugged | Supervisor, three bad readings | 6 ms | S6 |
| Elbow encoder frozen but answering | Supervisor, ten equal readings | 22 ms | S7 |
| Elbow magnet too weak or missing | Supervisor | 6 ms | S8 |
| A magnet at either joint creeps slowly while the links balance | Supervisor: the lower link is off vertical on average | 7° of slip at most | S9, S11 |
| CAN cable unplugged | ODrive watchdog and supervisor | 20 ms | C1 |
| Drive restarts | Drive forgets its state | At once | C5, C6 |
| Heartbeat lost | Supervisor | 38 ms | C7 |
| Stop message lost | ODrive watchdog | 20 ms | C9 |
| Control program crashes | ODrive watchdog | 20 ms | P1 |
| Control loop stalls for 14 ms | Supervisor | 16 ms | P2 |
| Controller returns an invalid number | Supervisor | 2 ms | P4 |
| Controller demands full torque | Supervisor, angle window | 3° past the window | P5 |
| Overspeed | Supervisor at 22 rad/s, then the ODrive | 25 rad/s | L1, L2 |
| Shoulder turns too far | Supervisor at 330° | 337° | L3 |
| Supply too high, too low | ODrive, supervisor | 2 ms, 12 ms | E4, E5 |
| Stop button | All three contacts | 2 ms | E1 |
| Stop button with a dead Pi | ODrive input | 6 ms | E2 |
| Stop button, only the supply cut works | Undervoltage | 16 ms | E3 |

The tests also show 80 s without a false stop, and 80 s with 1% of all CAN messages lost.

## Risks that remain

| Risk | What to do |
| --- | --- |
| Links that fall without power nearly use up the shoulder cable, and its plug is untested | Pull the plug apart with a luggage scale before the first run. After every fall, unwind the cable by hand |
| A creeping magnet is only noticed while the links balance or hang, not during the swing-up of about 2.4 s | Paint a line across each magnet holder and shaft, and look at it before each run |
| The propeller nut loosens, because the links reverse | Locking nut, threadlocker and a paint line across nut and link |
| Another program on the CAN bus keeps the drive's watchdog fed after a crash (test P3) | Close `odrivetool`. The supervisor stops if it sees a foreign command, but not if it has crashed |
| The ODrive cannot see a weak magnet at the shoulder | Check the magnet distance during assembly |
| Ten equal readings count as a frozen encoder | Relies on sensor noise. Confirm on the bench |
| The board is a clone with unknown parts | Stay at 5 A, and watch its temperature |
| The sensor on the motor's base lags behind the winding, and a broken wire looks like a cold motor | Run `setup_odrive.py` before each session; it refuses such a reading. Feel the motor after each of the first runs |
| The simulator leaves out heating, cogging and the brake resistor | Bring-up tests them in small steps |

## Audit of this version

| Check | Result |
| --- | --- |
| Can anything reach the motor without the supervisor? | No. `MotorDrive::send()` is called with the supervisor's decision, or with a stop when the program ends |
| Units and signs at the CAN boundary | Tested with known messages and both mounting directions |
| Memory, locks or files inside the control loop | None found by reading; a test covers memory in the controllers |
| Data races | None reported by ThreadSanitizer while the operator screen ran a complete session |
| Memory errors, undefined behaviour | None reported by AddressSanitizer and UBSan over all C++ tests |
| Agreement between CAD, configuration and simulators | Tested, and MuJoCo stays within about 3° of the C++ model |
| Control from another computer or web page | The server listens on this computer only and refuses foreign host names and requests without its own header |
