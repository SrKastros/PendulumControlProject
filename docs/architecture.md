# Architecture

The simulated and the real rig run the same controllers, the same safety supervisor and the same
control loop. Only the parts that touch hardware differ.

```mermaid
flowchart LR
    screen["Operator screen<br>ui/"] <-->|"HTTP, this computer only"| server["Server and telemetry<br>apps/rig/"]
    server -->|"start, stop, reset"| loop["Control loop, 500 Hz<br>ControlLoop"]
    loop -->|"reports, never waits"| server
    loop --> controller["Controller<br>pid, mpc, neural, swingup"]
    controller --> supervisor["SafetySupervisor<br>last word on every torque"]
    supervisor --> drive{"MotorDrive"}
    drive --> can["CanDrive<br>ODrive 3.6"]
    drive --> sim["SimRig<br>drive, cables, encoders, arm"]
```

## Folders

| Folder | Content | Depends on |
| --- | --- | --- |
| `include/pendulum`, `src` | Models, integrator, controllers, neural network. No I/O except reading files | Eigen, nlohmann/json |
| `include/pendulum/hw`, `src/hw` | Supervisor, control loop, ODrive and encoder drivers, simulated rig | The library above, Linux |
| `apps` | The programs | Both libraries, cpp-httplib |
| `ui` | Operator screen in plain HTML, CSS and JavaScript | Nothing |
| `hardware` | 3D model and everything generated from it, ODrive setup scripts | CadQuery, MuJoCo |
| `config` | Wiring, calibration and limits of the rig; weights of the network | |
| `tests` | C++ tests, among them the fault injection | GoogleTest |

## Programs

| Program | Use |
| --- | --- |
| `pendulum_rig` | Runs the rig with its operator screen, simulated or real |
| `pendulum_sim` | Compares controllers quickly in the terminal |
| `pendulum_mujoco` | Runs the controllers on the MuJoCo model and compares it with the C++ model |
| `train_policy` | Trains the neural network |

## One control cycle

Every 2 ms, `ControlLoop::cycle()`:

1. reads the newest drive feedback, the stop button and the operator's requests without waiting,
2. lets the supervisor check them and update angle and speed,
3. runs the selected controller, only if the motor is on,
4. lets the supervisor limit the torque or stop, and sends one command to the drive,
5. puts a report in a lock-free queue for the log and the screens.

Steps 1 to 5 take no locks. The matrices have fixed sizes, and a test fails if the MPC or the
network allocates memory. Files, network and JSON belong to other threads.

## Where each number lives

| Number | File |
| --- | --- |
| Sizes, masses, motor data, torque and speed limit | `hardware/parameters.yaml`, the only file to edit |
| The same, for the controllers | `hardware/generated/plant_parameters.json`, generated |
| CAN interface, firmware version, encoder zero, voltage limits, angle window | `config/drive.json` |
| Time limits and tolerances of the supervisor | `include/pendulum/hw/safety_supervisor.hpp` |
| Controller tuning | `src/controllers.cpp` |
| Current, speed and voltage limits inside the drive | `hardware/odrive/setup_odrive.py` |

After changing the mechanism, generate the files again and train the network again. A test fails if
the generated files are out of date.

## Extending it

- **New controller:** derive from `Controller<2, 1>`, implement `compute()` and `reset()`, and add
  its name to `src/controllers.cpp`. Every program and the operator screen then offer it.
- **New drive or encoder:** implement `MotorDrive`, `ArmEncoder` or `EstopContact`, and create it in
  `apps/rig/backend.cpp`.
- **Double pendulum:** the library has its model, linearisation and an MPC test. There is no
  mechanism or driver for it.

## Conventions

- SI units everywhere. Only the CAN driver converts, from encoder counts.
- Angle zero hangs down and π is upright. Positive is counter-clockwise seen from the front.
- A state lists all the angles, then all the rates.

## Decisions

| Decision | Reason |
| --- | --- |
| Torque control on the Pi, limits in the drive as well | The drive still protects the rig if the Pi fails |
| CAN instead of USB for control | Checked frames, isolation, steady timing |
| Works with the 0.5.1 firmware that Makerbase ships | Updating a clone can leave it unusable |
| Angle from the raw encoder count, not the drive's estimate | The estimate repeats old values after an encoder failure |
| MPC solver written here, without a library | One small problem with simple limits, no memory allocation |
| Network trained by imitation, inside the same supervisor | Predictable result in a minute, and it gets no extra authority |
| Server answers only on this computer | Nobody on the network can start the motor. Use an SSH tunnel to reach it from elsewhere |
