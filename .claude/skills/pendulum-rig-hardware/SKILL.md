---
name: pendulum-rig-hardware
description: Wire, configure, calibrate, bring up or debug the real pendulum rig with its ODrive 3.6 clone, one or two motors, AS5048A and AS5600 encoders, belts and Raspberry Pi.
---

# Pendulum rig hardware

Follow `docs/bring-up.md` stage by stage, and `docs/safety.md` for limits and faults. Correct `docs/assumptions.md` as values are measured.

## Before any motion

Ask the person beside the rig for a yes to each new motion. State the torque limit, the expected movement and how it stops. Never raise a limit or disable a check to make a run pass.

- The stop button cuts motor power and is within reach.
- The full circle of both links is guarded. Take the radius from `docs/safety.md`. Calibration runs without the links.
- If a cable crosses a joint, it is unwound. A person has to look: the encoders cannot tell a full turn from none. Its plug has been pulled apart once with a scale, at 3 to 10 N.
- If both joints turn without end, no wire crosses them, and each link has been turned five times by hand in both directions.
- Power is off before anything on the ODrive is plugged or unplugged.

## Facts that are easy to get wrong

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
- The shoulder encoder belongs to the ODrive and has MOSI tied high. The elbow encoder belongs to the Pi and needs MOSI.
- Two-pole magnet, magnetised across, centred within 0.25 mm, 0.5 to 2.5 mm from the chip.
- About 0.8 degrees accurate at best, far coarser than its 0.022 degree step.
- Its zero register can be written only once. Keep the zero in `config/drive.json`.

**AS5600:**

- 12 bits, I2C, up to 1 degree of error. Fine for the start angle and for finding a slipped belt, too coarse for speed control.
- Its address is always 0x36, so two of them need a multiplexer or two buses.
- Before use, check the status: magnet found, not too weak, not too strong.
- Never send its burn commands: they are permanent and limited in number.

## Two motors and belts

- Bring up one axis at a time, the other one unpowered. Then both without links, then both with links.
- Both axes share the supply and the brake resistor. Check braking with both at full speed. A supply cannot take energy back.
- Joint angle is motor angle divided by the belt ratio, plus an offset. The motor encoder alone does not know which turn it is in: set the offset at start from the joint sensor.
- Compare motor and joint sensor while running. A lasting difference means a slipped belt, a loose screw or a dead sensor: stop.
- A sensor on the base cannot see a slipped belt between itself and the link. Look at that belt before each session.
- Check the sign of each joint by hand, power off, before closing any loop. With a gear between them, two sensors turn opposite ways.
- Set belt tension with the tapping sound of the free span, and again after the first hours: printed parts creep.

## Electronics in the base

- Mains stays inside a closed, bought supply. The base has only its inlet.
- The brake resistor gets hot. Keep it away from printed parts, and give the closed base an air path and a heat switch.
- Keep motor wires away from encoder and CAN wires, and tie every wire before it reaches moving parts.

## Debugging

Record a log with `--log`, and look at the mode and fault columns first. `--monitor` shows count, voltage, state and error without moving the motor. Change one thing at a time, and write measured values with their date into `docs/HANDOFF.md`.
