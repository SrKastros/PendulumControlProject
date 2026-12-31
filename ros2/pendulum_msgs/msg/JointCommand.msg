# The one command for both joints, during one control period of 4 ms.
# Same fields and meaning as pendulum::JointCommand in include/pendulum/command.hpp.
# Index 0 is link 1 (shoulder), index 1 is link 2 (elbow). Angles are absolute: zero hangs down,
# counter-clockwise from the front is positive, full turns are kept.

uint8 TORQUE=1     # the drive follows torque
uint8 VELOCITY=2   # the drive follows velocity and adds torque
uint8 POSITION=3   # the drive follows position and adds velocity and torque

uint8 mode 1          # the numbers of control_mode in the ODrive
float64[2] position   # [rad]
float64[2] velocity   # [rad/s]
float64[2] torque     # at the links [N m]
