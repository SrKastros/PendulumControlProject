/**
 * @file robot_state.hpp
 * @brief The one state message: what the robot reports after every control cycle.
 */
#pragma once

#include <cstddef>
#include <cstdint>

#include "pendulum/command.hpp"
#include "pendulum/double_pendulum.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/**
 * @brief State of the robot at the end of one cycle, the same for every simulator and the real one.
 *
 * It is the counterpart of JointCommand. The operator screen, the log file and the ROS 2 message
 * `pendulum_msgs/RobotState` are all written from it. Units and signs are those of JointCommand.
 */
struct RobotState {
    Micros time = 0;                         ///< Start of the cycle.
    Vector<2> position = Vector<2>::Zero();  ///< Estimated angles of the links [rad].
    Vector<2> velocity = Vector<2>::Zero();  ///< Estimated speeds of the links [rad/s].
    /// Torques at the links [N m]: those the supervisor let through in torque mode, and those of
    /// the measured motor currents in the other modes.
    Vector<2> torque = Vector<2>::Zero();
    Reference reference;           ///< Where both links should be and how they should move.
    JointCommand requested;        ///< What the controller asked for.
    JointCommand command;          ///< What the supervisor let through to the drive.
    double bus_voltage = 0.0;      ///< Supply at the drive [V].
    double compute_time = 0.0;     ///< Time the controller took [us].
    Mode mode = Mode::Disarmed;    ///< Supervisor mode after the cycle.
    std::uint32_t faults = kNone;  ///< Bits of Fault.
    std::size_t controller = 0;    ///< Index of the selected controller.
    bool homed = false;            ///< The link angles are known.
    bool lowering = false;         ///< The motors are bringing both links down.
    DriveAction action =
        DriveAction::Silent;  ///< Decision sent to the drive, not an acknowledgement.
};

}  // namespace pendulum::hw
