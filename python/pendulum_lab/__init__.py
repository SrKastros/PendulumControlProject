"""Training and simulation of the double pendulum in MuJoCo and Isaac Lab.

The package trains policies with the commands, the drive and the observations of the C++ program,
so a policy file moves to the program, and later to the robot, without a change.

Modules:
    robot: Masses, friction and drive settings, read from the files that the C++ program reads.
    drive: The control law inside the ODrive, for many robots at once.
    model: Equations of motion and state observer, for many robots at once.
    task: Motion to follow, observations, rewards and random differences between robots.
    mujoco_env: The task in MuJoCo.
    isaac_env: The task in Isaac Lab.
    gym_env: One robot as a Gymnasium environment.
    policy: The network file that the C++ program loads.
    train: Training with PPO.
    serve: MuJoCo or Isaac Lab as the robot of the C++ program.
"""
