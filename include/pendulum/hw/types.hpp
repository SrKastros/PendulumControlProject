/// @file types.hpp
/// @brief Data exchanged between the controller, the safety supervisor and the hardware.
///
/// All values are SI. Angle zero is hanging down, positive is counter-clockwise. Index 0 is motor 1
/// with the upper link, index 1 is motor 2 with the lower one.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "pendulum/types.hpp"

namespace pendulum::hw {

/// Monotonic time in microseconds.
using Micros = std::int64_t;

/// ODrive axis states used here, the same in firmware 0.5.1 and 0.5.6.
enum class AxisState : std::uint8_t { Undefined = 0, Idle = 1, ClosedLoop = 8 };

/// Motors of the rig. Both hang on one drive.
inline constexpr std::size_t kMotors = 2;

/// Latest feedback of one axis of the drive. Each part keeps its own arrival time.
struct AxisFeedback {
    Micros heartbeat_time = -1;              ///< Arrival of frame 0x001, or -1 if never seen.
    Micros angle_time = -1;                  ///< Arrival of frame 0x00A, or -1 if never seen.
    std::uint32_t axis_error = 0;            ///< Error bits of the axis; zero is healthy.
    AxisState state = AxisState::Undefined;  ///< What the axis is doing.
    bool subsystem_error = false;  ///< Motor, encoder or controller flag in the heartbeat.
    double motor_angle = 0.0;      ///< Motor [rad], wrapped, from the single-turn count.
};

/// Latest feedback received from the drive.
struct DriveFeedback {
    std::array<AxisFeedback, kMotors> axes;  ///< Motor 1, motor 2.
    Micros bus_time = -1;                    ///< Arrival of frame 0x017, or -1 if never seen.
    double bus_voltage = 0.0;                ///< [V]
    bool foreign_sender = false;             ///< Another program sent a command to the drive.
};

/// What the supervisor wants sent to both axes of the drive this cycle.
enum class DriveAction : std::uint8_t {
    Silent,           ///< Send nothing, so the drive watchdog runs out.
    Torque,           ///< Send the torque in SupervisorOutput::torque.
    EnterClosedLoop,  ///< Request closed loop, then send zero torque.
    ClearErrors,      ///< Clear drive errors, then send zero torque.
    Estop             ///< Send the emergency stop frame 0x002.
};

/// Fault bits. They latch until an explicit reset. One fault stops both motors.
enum Fault : std::uint32_t {
    kNone = 0,
    kEstopOpen = 1u << 0,
    kHeartbeatLost = 1u << 1,
    kMotorAngleLost = 1u << 2,
    kDriveError = 1u << 3,
    kDriveNotArmed = 1u << 4,
    kEncoderJump = 1u << 5,  ///< A motor angle changed more than any motor can turn.
    kEncoderFrozen = 1u << 6,
    kSpeedLimit = 1u << 7,
    kOffReference =
        1u << 8,  ///< A link is far from where it should be: blocked, or a belt slipped.
    kBusVoltage = 1u << 9,
    kLoopOverrun = 1u << 10,
    kBadCommand = 1u << 11,
    kArmTimeout = 1u << 12,
    kOperatorStop = 1u << 13,
    kOperatorLost = 1u << 14,
    kForeignSender = 1u << 15,
    kHomeUnknown = 1u << 16,  ///< The operator has to hang both links straight and confirm it.
    kNotHanging = 1u << 17,   ///< Confirmed, but an encoder says that a link hangs askew.
    kAxisUpper = 1u << 30,    ///< Tells where: motor 1 or the upper link. Never set alone.
    kAxisLower = 1u << 31     ///< Tells where: motor 2 or the lower link. Never set alone.
};

/// @brief Lists the names of the set fault bits, separated by "+".
std::string faultNames(std::uint32_t faults);

}  // namespace pendulum::hw
