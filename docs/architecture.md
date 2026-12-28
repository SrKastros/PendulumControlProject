# Architecture

The simulated and the real robot run the same controllers, the same safety supervisor and the same
control loop. Only the parts that touch hardware differ.

```mermaid
flowchart LR
    screen["Operator screen<br>ui/"] <-->|"HTTP, this computer only"| server["Server and telemetry<br>apps/rig/"]
    server -->|"start, stop, motion"| loop["Control loop, 250 Hz<br>ControlLoop"]
    loop -->|"reports, never waits"| server
    loop --> reference["ReferenceGenerator<br>smooth motion"]
    reference --> controller["Observer and controller<br>pid, mpc or neural"]
    controller --> supervisor["SafetySupervisor<br>last word on every torque"]
    supervisor --> drive{"MotorDrive"}
    drive --> can["CanDrive<br>ODrive 3.6, two motors"]
    drive --> sim["SimRig<br>drive, cables, encoders, links"]
```

## Folders

| Folder | Content | Depends on |
| --- | --- | --- |
| `include/pendulum`, `src` | Model, observer, motion, controllers, neural network. No I/O except reading files | Eigen, nlohmann/json |
| `include/pendulum/hw`, `src/hw` | Supervisor, control loop, ODrive driver, stop button, simulated robot | The library above, Linux |
| `apps` | The programs | Both libraries, cpp-httplib |
| `ui` | Operator screen in plain HTML, CSS and JavaScript | Nothing |
| `hardware` | 3D model, strength, wiring and everything generated from them, ODrive setup script | build123d and others, see its README |
| `config` | Wiring, calibration and limits; weights of the network | |
| `tests` | C++ tests, among them the fault injection | GoogleTest |

## Programs

| Program | Use |
| --- | --- |
| `pendulum_rig` | Runs the robot with its operator screen, simulated or real |
| `pendulum_sim` | Compares controllers quickly in the terminal |
| `pendulum_mujoco` | Runs the controllers on the MuJoCo model and compares it with the C++ model |
| `train_policy` | Trains the neural network |

## One control cycle

Every 4 ms, `ControlLoop::cycle()`:

1. reads the newest drive feedback, the stop button and the operator's requests without waiting,
2. lets the supervisor check them and turn motor angles into link angles,
3. updates the state observer and the reference, and runs the selected controller if the motors are on,
4. lets the supervisor limit the torques or stop, and sends one command to each motor,
5. puts a report in a lock-free queue for the log and the screen.

Steps 1 to 5 take no locks. The matrices have fixed sizes, and a test fails if the MPC or the
network allocates memory. Files, network and JSON belong to other threads.

## Where each number lives

| Number | File |
| --- | --- |
| Sizes of every part | `hardware/cad/params.py` |
| Masses, lengths, friction, torque and speed limit for the controllers | `hardware/generated/plant_parameters.json`, written by `hardware/analysis/plant.py` |
| CAN device, firmware version, encoder zeros, current, voltage and motion limits | `config/drive.json` |
| Time limits and tolerances of the supervisor | `include/pendulum/hw/safety_supervisor.hpp` |
| Controller tuning | `src/controllers.cpp`, `include/pendulum/controllers.hpp` |
| Current, speed and voltage limits inside the drive | `hardware/odrive/setup_odrive.py` |

After changing the mechanism, generate the files again as
[hardware/README.md](../hardware/README.md) shows, then run `train_policy`.

## Extending it

- **New controller:** derive from `FeedbackLaw`, implement `correction()`, and add its name to
  `src/controllers.cpp`. It only corrects errors; `TrackingController` adds the torque of the model. Every
  program and the operator screen then offer it.
- **New drive or stop button:** implement `MotorDrive` or `EstopContact`, and create it in `apps/rig/backend.cpp`.

## Conventions

- SI units everywhere. Only the CAN driver converts, from encoder counts.
- Angle zero hangs down and π is upright. Positive is counter-clockwise seen from the front.
- A state is `[link 1 angle, link 2 angle, link 1 speed, link 2 speed]`. Both angles are absolute,
  because motor 2 turns link 2 against the tower, not against link 1.
- Torques, friction and limits are given at the links. `CanDrive` divides by the belt ratio.
- In the code link 1 is `upper` and link 2 is `lower`.

## Decisions

| Decision | Reason |
| --- | --- |
| Torque control on the Pi, limits in the drive as well | The drive still protects the robot if the Pi fails |
| CAN instead of USB for control | Checked frames, steady timing |
| Works with the 0.5.1 firmware that Makerbase ships | Updating a clone can leave it unusable |
| Angle from the raw encoder count, not the drive's estimate | The estimate repeats old values after an encoder failure |
| No sensor at the joints | The operator hangs the links straight at the start; the motor encoders count from there |
| Observer for the controllers, plain filters for the supervisor | The supervisor must not depend on the model being right |
| MPC solver written here, without a library | One small problem with simple limits, no memory allocation |
| Network trained by imitation, inside the same supervisor | Predictable result in a minute, and it gets no extra authority |
| Server answers only on this computer | Nobody on the network can start the motors. Use an SSH tunnel to reach it from elsewhere |
