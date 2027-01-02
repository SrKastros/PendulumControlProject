# First start of the real robot

Spanish version: steps 16 to 22 of [es/construir.md](es/construir.md). Change both.

> **Draft on hold.** [Unresolved protection and mechanical checks](es/auditoria-fisica.md) require qualified review.
> A link drop during save or restart leaves persistence unconfirmed. Only an independent readback after restart can verify it.

Finish each stage before the next, and stop at the first surprise. From stage 3 on, a second person
stands beside the robot with a hand near the stop button, and gives a yes before each new movement. Read
[safety.md](safety.md) first. Build the robot as [build.md](build.md) shows.

**Pull the mains plug and wait a minute before you plug or unplug anything on the ODrive.**

## Stage 1: the ODrive on USB, motors not connected

The motors stay unplugged at their bullet connectors. The thermistors are connected.

1. Check that the board is an XDrive 3.6 with two motor outputs, as [xdrive.md](xdrive.md) shows.
2. Measure the supply voltage and the brake resistor, cable included, with a multimeter.
3. Install the ODrive Python package that matches the firmware:

   ```sh
   python3 -m venv ~/odrive && . ~/odrive/bin/activate && pip install odrive==0.5.1.post0
   sudo ~/odrive/bin/odrivetool udev-setup        # Linux only
   ```

4. Check, write, and check again, with your own two measurements:

   ```sh
   python3 hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0
   python3 hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0 --apply
   python3 hardware/odrive/setup_odrive.py --meter-volts 24.1 --brake-ohms 2.0
   ```

   The script never moves a motor. It stops at any board or firmware it does not know. Do not install other
   firmware to get past it. If it reports 0.5.6, set `"firmware": "0.5.6"` in `config/drive.json`.

- [ ] The last check ends with "All settings match", and both motor temperatures are those of the room.
- [ ] Hold one thermistor between two fingers. Only the temperature of that motor rises.
- [ ] The stop button switches the ODrive off, also with the Raspberry Pi switched off.

## Stage 2: the Raspberry Pi and both encoders, motors not connected

1. Write Ubuntu Server 24.04, 64 bit, to the card with Raspberry Pi Imager, with your Wi-Fi, user and SSH. A Pi 3 has 1 GB of memory and
   compiling takes as much, so add 2 GB of swap first. It can take more than an hour:

   ```sh
   sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile
   sudo apt update && sudo apt install -y git g++ cmake ninja-build pkg-config can-utils python3-venv \
       libeigen3-dev nlohmann-json3-dev libcpp-httplib-dev
   git clone https://github.com/SrKastros/PendulumControlProject.git && cd PendulumControlProject
   cmake -S . -B build -G Ninja -DPENDULUM_BUILD_TESTS=OFF && cmake --build build --target pendulum_rig -j 1
   ```

   Try the position test of stage 4 in simulation first: `./build/pendulum_rig --controller pid`.
2. Read the crystal on the CAN board: `12.000` or `8.000`. Add these lines to the end of
   `/boot/firmware/config.txt`, as in its [manual](https://www.waveshare.com/wiki/RS485_CAN_HAT), with
   `oscillator=8000000` for the second, and restart:

   ```text
   dtparam=spi=on
   dtoverlay=mcp2515-can0,oscillator=12000000,interrupt=25,spimaxfrequency=2000000
   ```

   Then start CAN:

   ```sh
   sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
   ```

3. Watch the encoders:

   ```sh
   ./build/pendulum_rig --backend odrive --monitor
   ```

   This mode sends no command.

4. Turn link 1 counter-clockwise, seen from the front, then link 2. If a count falls, set `"direction": -1`
   for that motor in `config/drive.json`.

- [ ] Each count passes smoothly through a full turn of the motor, and flickers by a few counts at rest.
- [ ] Turning link 1 changes the first count, and turning link 2 the second. If not, the chip selects are swapped.
- [ ] CAN runs for ten minutes without errors: `ip -details -statistics link show can0`.

## Stage 3: the motors, without their belts

The load of the arm spoils the calibration, and a wrong setting could throw the arm. So loosen both cradles,
push the motors up, and walk each belt backwards off its large pulley. It cannot leave the small pulley, because the
encoder stands behind it. Tie it aside so that it touches nothing. If a belt does not come off, take out the module.
Then plug in the motors.

1. In `odrivetool`, calibrate motor 1 and save. It beeps and turns slowly:

   ```python
   odrv0.axis0.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
   dump_errors(odrv0)                              # must show no error
   odrv0.axis0.motor.config.pre_calibrated = True
   odrv0.axis0.encoder.config.pre_calibrated = True
   odrv0.save_configuration()
   ```

   Do the same for motor 2 with `axis1`.

2. Compare `odrv0.axis0.motor.config.phase_resistance` with 0.145 ohm. Both motors should agree within 10 %.
3. Turn each motor on with a small torque. It must turn in the direction in which `encoder.pos_estimate` rises, and it
   is held by the speed limit. Turn it off again:

   ```python
   odrv0.axis0.controller.input_torque = 0.01
   odrv0.axis0.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
   odrv0.axis0.requested_state = AXIS_STATE_IDLE
   ```

4. Close `odrivetool`. Switch the watchdog on: run the setup script again with `--apply --watchdog`.

- [ ] The stop button stops a turning motor.
- [ ] After ten minutes at rest, switched on, no motor is hot.

Pull the plug, put the belts back and tension them.

## Stage 4: position test with PID, with little current

1. In `config/drive.json`, set the first limits:

   ```json
   "current_a": 4.0, "motion_speed_rad_s": 2.0, "motion_acceleration_rad_s2": 5.0
   ```

   The drive already has the first stage: 4 A and 4 turn/s. The static model predicts 2.48 A to hold link 1 level
   with 95% transmission efficiency. Acceleration, friction and losses affect the required current.
2. Find the zeros with `--monitor` and the motors off. Hang both links straight down; friction can hold link 2, so
   straighten it by hand along the edge of link 1. Come from the left and note both counts, then from the right. Write the
   middle values as `"zero_count"` in `config/drive.json`. A second look from the front should show the links in line with
   the tower's middle.
3. Give the program real-time priority: add `<user> - rtprio 90` and `<user> - memlock unlimited` to
   `/etc/security/limits.conf`, then sign in again.
4. Check the screws of the four feet and the paint marks on both M5 screws, put safety glasses on, clear 2.5 m in front and at both sides, stand behind the robot, and start the
   program with PID. Without `--controller pid` it starts with MPC:

   ```sh
   ./build/pendulum_rig --backend odrive --controller pid --log pid.csv
   ```

   Open the screen from a laptop through `ssh -L 8080:localhost:8080 <pi>`. "Clear fault" is expected once, because the
   drive's watchdog ran out before the program started.
5. Hang the links straight, press **Both links hang straight**, wait for **Ready**, and press **Start motors**. The arm
   should hold still.
6. Move link 1 to 10° and back, then link 2. Then the same with 30°. Then link 1 to 90°, and with it there link 2 to 90°, 0° and -90°. Bring both to
   0° and end with **Lower and switch off**. The state "Stopped" after that is normal.

| | In simulation | Accept on the robot |
| --- | --- | --- |
| Angle against the dashed target | 0.1° | 2° at rest, 5° in motion |
| Time to 10°, 30° and 90° | 0.4, 0.7 and 1.2 s | about the same |
| Torque of link 1 at rest at 90° | 0.20 N·m (gravity term 0.203 N·m) | 0.18 to 0.30 N·m |
| A phone's level on the link at 90° | | level within 3° |

The last column is a chosen start, not a measurement: nobody has built the robot. If the arm hums or shakes, press stop, lower `kPidBandwidth` in
`src/controllers.cpp` from 20 to 12 and compile again.

- [ ] The arm goes the way the screen shows. If a link runs the wrong way, press stop and repeat step 4 of stage 2.
- [ ] Trip each fault once on purpose, with the arm near hanging: stop button, closed browser, program ended with
  `kill -9`, CAN off with `sudo ip link set can0 down`, and a link held back with a padded stick, never with the
  hand.
- [ ] The log shows no gap between cycles above 8 ms.
- [ ] Draw a pencil line over each belt and pulley. After ten movements the lines still meet.

## Stage 5: full limits

1. Weigh link 1 and link 2 before you mount them, or compare the holding torque in the log with the model. Correct
   the model if they differ by more than 10 %.
2. Run the setup script with `--stage final --watchdog --apply`, which allows 5 A and 10 turn/s.
3. Put the limits of `config/drive.json` back to 5 A, 6 rad/s and 18 rad/s², in two or three steps.
4. Repeat the stop tests. Then use **Turn without end**, first slowly.
5. After ten minutes check motors, cradles, ODrive and brake resistor. The motors must stay below 50 °C, because PETG
   softens at about 70 °C.

## Later: speed and position commands

The program starts with torque commands only. The controllers `cascade`, and `rl` if its policy uses another mode, need the loops inside
the drive, whose gains so far come from simulation. Do this only after stage 5, with a second person at the stop button:

1. Check that the drive has the gains of `config/drive.json`: run the setup script without `--apply`.
2. Lower `vel_gain` and `vel_integrator_gain` of both axes to a quarter in that file, and write them with the script.
3. Set `"allowed_on_real_motors": true` and the first limits of stage 4, and choose **Loops inside the ODrive** on the screen.
4. Raise the gains in small steps until the arm follows well. Stop at the first hum, and go back by a third.
   Until then do not use the other controllers: the speed limiter of the drive uses `vel_gain` too, and a low value cuts their torque.

- [ ] In position mode, "Clear fault" and a new start leave the arm where it is. The drive counts its position from its own
  start, and `CanDrive` converts it; this conversion was only tested in simulation.

## If something fails

| Symptom | Likely cause |
| --- | --- |
| "The motor drive is silent" | CAN not started, wrong crystal frequency, a missing 120 ohm, or CAN high and low swapped. Firmware 0.5.1 may also have started at its old speed: try `bitrate 250000`, only to look |
| "Both links hang straight" is refused | Zero or direction wrong, a link more than 6° off, or a belt has slipped |
| Encoder fault now and then | Firmware 0.5.1 stops at 0.5 % bad readings. Move the cable away from the phases |
| Calibration of one motor fails | Encoder gap or magnet, or the chip selects are swapped |
| Undervoltage when starting | Loose 24 V wire, or the supply limits its current |
| ODrive goes off after hard braking | The thermal cut-out has opened. Let the resistor cool and look for the cause |
