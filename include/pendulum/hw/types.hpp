/// @file types.hpp
/// @brief Data exchanged between the controller, the safety supervisor and the hardware.
///
/// All values are SI. Angle zero is hanging down, positive is counter-clockwise.
#pragma once

#include <cstdint>
#include <string>

namespace pendulum::hw {

/// Monotonic time in microseconds.
using Micros = std::int64_t;

/// ODrive axis states used here, the same in firmware 0.5.1 and 0.5.6.
enum class AxisState : std::uint8_t { Undefined = 0, Idle = 1, ClosedLoop = 8 };

/// Latest feedback received from the drive. Each part keeps its own arrival time.
struct DriveFeedback {
    Micros heartbeat_time = -1;              ///< Arrival of frame 0x001, or -1 if never seen.
    Micros angle_time = -1;                  ///< Arrival of frame 0x00A, or -1 if never seen.
    Micros bus_time = -1;                    ///< Arrival of frame 0x017, or -1 if never seen.
    std::uint32_t axis_error = 0;            ///< Error bits of the axis; zero is healthy.
    AxisState state = AxisState::Undefined;  ///< What the axis is doing.
    bool subsystem_error = false;  ///< Motor, encoder or controller flag in the heartbeat.
    double motor_angle = 0.0;      ///< Shoulder [rad], wrapped, from the single-turn count.
    double bus_voltage = 0.0;      ///< [V]
    bool foreign_sender = false;   ///< Another program sent a command to the drive.
};

/// One reading of the elbow encoder, taken by the Raspberry Pi.
struct ElbowSample {
    bool valid = false;      ///< Parity correct and error flag clear.
    bool magnet_ok = false;  ///< OCF set; COF, COMP High and COMP Low clear.
    double angle = 0.0;      ///< Lower link relative to the upper one [rad], wrapped.
};

/// What the supervisor wants sent to the drive this cycle.
enum class DriveAction : std::uint8_t {
    Silent,           ///< Send nothing, so the drive watchdog runs out.
    Torque,           ///< Send the torque in SupervisorOutput::torque.
    EnterClosedLoop,  ///< Request closed loop, then send zero torque.
    ClearErrors,      ///< Clear drive errors, then send zero torque.
    Estop             ///< Send the emergency stop frame 0x002.
};

/// Fault bits. They latch until an explicit reset.
enum Fault : std::uint32_t {
    kNone = 0,
    kEstopOpen = 1u << 0,
    kHeartbeatLost = 1u << 1,
    kMotorAngleLost = 1u << 2,
    kDriveError = 1u << 3,
    kDriveNotArmed = 1u << 4,
    kElbowEncoderLost = 1u << 5,
    kMagnet = 1u << 6,
    kElbowSpeedLimit = 1u << 7,
    kAngleLimit = 1u << 8,
    kSpeedLimit = 1u << 9,
    kBusVoltage = 1u << 10,
    kLoopOverrun = 1u << 11,
    kBadCommand = 1u << 12,
    kArmTimeout = 1u << 13,
    kEncoderFrozen = 1u << 14,
    kOperatorStop = 1u << 15,
    kOperatorLost = 1u << 16,
    kForeignSender = 1u << 17,
    kRestCheckMissing = 1u << 18,  ///< Blocks arming only: let both links hang still first.
    kTurnsUnknown = 1u << 19,      ///< The operator has to look at the shoulder cable first.
    kEncoderDrift = 1u << 20       ///< The lower link reads off vertical on average.
};

/// @brief Lists the names of the set fault bits, separated by "+".
std::string faultNames(std::uint32_t faults);

}  // namespace pendulum::hw
