---
name: pendulum-rig-hardware
description: Wire, configure, calibrate, bring up or debug the real pendulum rig with its ODrive 3.6 clone, AS5048A encoders and Raspberry Pi.
---

# Pendulum rig hardware

Follow `docs/bring-up.md` stage by stage, and `docs/safety.md` for limits and faults. Correct `docs/assumptions.md` as values are measured.

## Before any motion

Ask the person beside the rig for a yes to each new motion. State the torque limit, the expected movement and how it stops. Never raise a limit or disable a check to make a run pass.

- The stop button cuts motor power and is within reach.
- The full circle of both links, 400 mm radius, is guarded. Calibration runs without the links.
- The shoulder cable is unwound. A person has to look: the encoders cannot tell a full turn from none.
- The plug in the shoulder cable has been pulled apart once with a scale, at 3 to 10 N.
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

## Debugging

Record a log with `--log`, and look at the mode and fault columns first. `--monitor` shows count, voltage, state and error without moving the motor. Change one thing at a time, and write measured values with their date into `docs/HANDOFF.md`.
