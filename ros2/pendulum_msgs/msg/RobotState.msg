# The one state, sent after every control cycle by every simulator and by the real robot.
# Same fields and meaning as pendulum::hw::RobotState in include/pendulum/hw/robot_state.hpp.
# Units, signs and order are those of JointCommand.

uint8 DISARMED=0
uint8 ARMING=1
uint8 ACTIVE=2
uint8 FAULT=3
uint8 RECOVERING=4

std_msgs/Header header             # time of sending
float64 time                       # time of the cycle; simulated time in a simulation [s]
float64[2] position                # estimated angles [rad]
float64[2] velocity                # estimated speeds [rad/s]
float64[2] torque                  # at the links [N m]
float64[2] reference_position      # where the links should be now [rad]
float64[2] reference_velocity      # [rad/s]
float64[2] reference_acceleration  # [rad/s^2]
JointCommand requested             # what the controller asked for
JointCommand command               # what the safety supervisor let through to the drive
float64 bus_voltage                # [V]
float64 compute_time               # time the controller took [us]
uint8 mode                         # of the safety supervisor
uint32 faults                      # bits of pendulum::hw::Fault
string fault_names                 # the same in words, joined by +
string controller                  # name of the selected controller
bool homed                         # the link angles are known
bool lowering                      # the motors are bringing both links down
