# Bring-up of the real rig

Finish each stage before the next, and stop at the first surprise. From stage 3 on, a second person
stands beside the rig with a hand near the stop button. Read [safety.md](safety.md) first, and
correct every value that you can now measure in [assumptions.md](assumptions.md).

## Wiring

**Switch the supply off before you plug or unplug anything on the ODrive.**

| From | To | Notes |
| --- | --- | --- |
| Motor, three phases | ODrive M0 | Any order; calibration finds the direction |
| AS5048A clock, MISO, 3.3 V, ground | SPI pins on ODrive J3 | Short shielded cable, away from the motor wires. Join VDD5V and VDD3V on the encoder |
| AS5048A chip select | ODrive GPIO4 | |
| AS5048A data input (MOSI) | Its own 3.3 V | One line less that can pick up noise |
| ODrive J3 pin 3, pin 4 | CAN high, CAN low of the Pi's CAN board | Twisted pair, 120 ohm at both ends. Set the ODrive switch to "CAN 120R" |
| Brake resistor | ODrive AUX | On the drive's side of the contactor |
| Stop button, contact 1 | Coil of a DC contactor in the +24 V wire | Cuts the power without software |
| Stop button, contact 2 | ODrive GPIO6 to ground | |
| Stop button, contact 3 | Pi GPIO17 to ground | |

All three contacts are closed while the button is released, so a broken wire also stops the rig. The
Pi has its own supply. Use an isolated CAN board, or exactly one ground wire between Pi and ODrive.

Pin numbers follow the published schematic of the Makerbase 3.6. Compare them with the labels on
your board.

## Stage 1: the ODrive on USB, motor not connected

1. Read the label. The program expects a 3.6 with two motor outputs, 24 V version. The 56 V version
   works with the same settings.
2. Measure the supply and the brake resistor, cable included, with a multimeter.
3. Install the ODrive Python package that matches the firmware:

   ```sh
   pip install odrive==0.5.1.post0
   ```

4. Check, then write the settings, with your own two measurements:

   ```sh
   python3 hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0
   python3 hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0 --apply
   ```

   The script never moves the motor. It stops at any board or firmware it does not know. Do not
   install other firmware to get past it. If it reports 0.5.6, set `"firmware": "0.5.6"` in
   `config/drive.json`.

- [ ] The settings survive a restart.
- [ ] The stop button opens all three contacts, and the contactor opens with the Pi switched off.

## Stage 2: the Pi and the encoder, motor not connected

1. Start CAN. The overlay for your CAN board is in its manual.

   ```sh
   sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
   ```

2. Build the project on the Pi as the README shows, then watch the encoder:

   ```sh
   ./build/pendulum_rig --backend odrive --monitor
   ```

3. Turn the shaft counter-clockwise, seen from the front. If the count falls, set `"direction": -1`
   in `config/drive.json`.

- [ ] The count passes smoothly through a full turn, and flickers by a few counts at rest.
- [ ] CAN runs for ten minutes without errors: `ip -details -statistics link show can0`.

## Stage 3: the motor, without the arm

Take the arm off. Gravity spoils the calibration.

1. In `odrivetool`, calibrate and save. The shaft beeps and turns slowly:

   ```python
   odrv0.axis0.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
   dump_errors(odrv0)                              # must show no error
   odrv0.axis0.motor.config.pre_calibrated = True
   odrv0.axis0.encoder.config.pre_calibrated = True
   odrv0.save_configuration()
   ```

2. Compare the measured `odrv0.axis0.motor.config.phase_resistance` with 0.145 ohm.
3. Still in `odrivetool`, turn the motor on with a small torque. The shaft must turn in the
   direction in which `odrv0.axis0.encoder.pos_estimate` rises. Turn it off again:

   ```python
   odrv0.axis0.controller.input_torque = 0.01
   odrv0.axis0.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
   odrv0.axis0.requested_state = AXIS_STATE_IDLE
   ```

4. Close `odrivetool`. Switch the watchdog on by running the setup script again with `--apply
   --watchdog`.

- [ ] The stop button stops the turning motor.

## Stage 4: the arm, with little current

1. Mount the arm, tighten the nut, and paint a line across nut and arm.
2. Find the zero. Let the arm settle from the left and note the count, then from the right. Write
   the middle of both in `"zero_count"` in `config/drive.json`. Friction can hold the arm up to 6°
   away from the true zero, so one reading is not enough.
3. Give the program real-time priority, for example by adding `<user> - rtprio 90` and
   `<user> - memlock unlimited` to `/etc/security/limits.conf`, then sign in again.
4. Start with the arm guarded, at 3 A and 1 turn/s in the drive:

   ```sh
   ./build/pendulum_rig --backend odrive --log first-run.csv
   ```

   Open the screen on the Pi, or from a laptop through `ssh -L 8080:localhost:8080 <pi>`.
   "Clear fault" is expected once, because the drive's watchdog ran out before the program started.
   Wait for **Ready**, lift the arm upright by hand, start the motor, and let go gently.

- [ ] Trip each fault once on purpose: stop button, closed browser, program ended with `kill -9`,
  arm pushed out of its window. For a CAN fault use `sudo ip link set can0 down`, not the cable.
- [ ] The log shows no gap between cycles above 3 ms.

At this stage the motor gives at most 0.069 N·m, and less while moving. The controllers expect
0.10 N·m, so the arm falls sooner than in simulation.

## Stage 5: full limits

1. Weigh the arm, and measure the torque constant with a known weight on a lever. Correct
   `hardware/parameters.yaml`, generate the files, and train the network again.
2. Run the setup script with `--stage final --watchdog --apply`, which allows 5 A and 4 turn/s.
3. Repeat the stop tests. Balance within the ±30° window for ten minutes, and check the temperature
   of the motor and the drive.
4. Only then swing up from hanging:

   ```sh
   ./build/pendulum_rig --backend odrive --window full --controller swingup
   ```

## If something fails

| Symptom | Likely cause |
| --- | --- |
| "The motor drive is silent" | CAN not started, wrong bit rate, missing 120 ohm, or CAN high and low swapped |
| "Let the arm hang down" never clears | Zero or direction wrong, or the magnet has slipped |
| Encoder fault now and then | Firmware 0.5.1 stops at 0.5% bad readings. Shorten the cable, and move it away from the phases |
| Motor pushes the arm away from upright | Direction wrong. Repeat stage 2, step 3 |
| Undervoltage when starting | Supply limits its current below 5 A |
