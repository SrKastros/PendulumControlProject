---
name: pendulum-rig-hardware
description: Wire, configure, calibrate, bring up or debug the real pendulum rig with its XDrive 3.6 (ODrive 3.6 clone), two motors, AS5048A encoders, belts and Raspberry Pi.
---

# Pendulum rig hardware

Follow `docs/bring-up.md` stage by stage, and `docs/safety.md` for limits and faults. Correct `docs/assumptions.md` as values are measured.

## Before any motion

Ask the person beside the rig for a yes to each new motion. State the torque limit, the expected movement and how it stops. Never raise a limit or disable a check to make a run pass.

- The stop button cuts motor power and is within reach.
- The robot stands on the printed feet of its two rails, on a dry, level table. About 0.9 kg at the raised tip tips it over, so nobody leans on it. There is no screen, and a broken link flies sideways or up, so people wear safety glasses, stand behind the robot and keep 2.5 m away in front and at the sides. The links sweep 250 mm.
- Motor calibration runs with the belts off the motor pulleys.
- Each link has been turned by hand through several turns, both ways, without touching anything.
- Both links hang straight before that is confirmed on the screen, see below.
- Power is off before anything on the ODrive is plugged or unplugged.

## Facts that are easy to get wrong

**The board** is a Makerbase XDrive 3.6, see `docs/xdrive.md`. ODrive does not support it. The XDrive-S and XDrive Mini drive one motor and do not fit.

- Never run `odrivetool dfu` or accept its offer to update.
- Chip selects go to GPIO 4 and 5. GPIO 1, 2 and 6 to 8 have noise filters.

**Firmware 0.5.1**, as Makerbase ships it:

- It sends only the heartbeat. Angle (0x00A) and bus voltage (0x017) must be requested with remote frames.
- Every frame to the axis feeds its watchdog, requests included. After a stop the program is silent for 60 ms, so the watchdog can fire.
- It stops at 0.5% bad encoder readings. 0.5.6 accepts 5%.
- `can.config.baud_rate` is read-only. Use `can.set_baud_rate()`.

**Firmware 0.5.6** can hang at the start on clones whose permanent memory names another board. Run `hardware/odrive/check_board_id.py` on a dump before flashing. There is no need to flash: 0.5.1 works.

**Both versions:**

- In torque mode the drive caps torque at `(vel_limit - speed) * vel_gain`, even at rest. If a controller feels weak, look here first.
- The torque input is kept while the motor is off, so zero it before arming.
- Supply voltage divided by brake resistance must exceed the current limit plus its margin.
- Use documentation for ODrive v3. Pages for Pro and S1 use other names.

**AS5048A:**

- 14 bits, SPI mode 1, at most 10 MHz. The answer comes in the next frame.
- An all-zero answer passes parity and error checks, so a shorted wire reads as a valid angle of zero.
- Both encoders sit at the motors, on the SPI of the ODrive, each with its own chip select and with MOSI tied high. If turning link 1 changes the second count, the chip selects are swapped.
- Two-pole magnet, magnetised across, centred within 0.25 mm, 0.5 to 2.5 mm from the chip.
- About 0.8 degrees accurate at best, far coarser than its 0.022 degree step.
- Its zero register can be written only once. Keep the zeros in `config/drive.json`.

## Two motors and belts

- Bring up one axis at a time, the other one unpowered. Then put the belts on, and start with little current and small movements.
- Both axes share the supply and the brake resistor. Check braking with both at full speed. A supply cannot take energy back.
- Motor 1 turns link 1. Motor 2 turns the absolute angle of link 2, through a shaft inside the shoulder and a belt inside link 1. The ratio is 3.75 for both.
- **There is no sensor at the joints.** A hanging link fits four motor angles, 24 degrees apart at the link. After each start of the program, or a loss of the drive, a person hangs both links straight, looks from the front, and confirms. Friction can hold link 2 off straight. A wrong confirmation gives wrong angles.
- **A slipped belt is not noticed while running.** Draw a pencil line over belts and pulleys, and look at it before each session.
- If a count falls while its link turns counter-clockwise, seen from the front, set `"direction": -1` for that motor. Check this by hand before closing any loop.
- Set belt tension as `docs/build.md` says, and again after the first hours: printed parts creep.

## Electronics in the base

- Mains stays inside a closed, bought supply. Never open it.
- The brake resistor gets hot. Keep it away from printed parts, and give the closed base an air path and a heat switch.
- Keep motor wires away from encoder and CAN wires, and tie every wire before it reaches moving parts.

## Debugging

Record a log with `--log`, and look at the mode and fault columns first. `--monitor` shows count, voltage, state and error without moving the motor. Change one thing at a time, and write measured values with their date into `docs/assumptions.md`.
