/**
 * @file can_simple.hpp
 * @brief Messages of the ODrive 0.5 "CAN Simple" protocol, without any I/O.
 *
 * Layouts follow docs/can-protocol.rst and Firmware/communication/can/can_simple.cpp at the tag
 * fw-v0.5.6. Version 0.5.1 uses the same layouts. All fields are little-endian.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "pendulum/command.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::hw::can {

/// Command numbers, the lower five bits of the identifier.
enum class Command : std::uint8_t {
    Heartbeat = 0x001,
    Estop = 0x002,
    SetAxisState = 0x007,
    EncoderCount = 0x00A,
    SetControllerMode = 0x00B,
    SetInputPosition = 0x00C,
    SetInputVelocity = 0x00D,
    SetInputTorque = 0x00E,
    MotorCurrent = 0x014,
    BusVoltage = 0x017,
    ClearErrors = 0x018
};

/// One classic CAN frame with a standard 11-bit identifier.
struct Frame {
    std::uint32_t id = 0;                ///< Node and command, see frameId().
    std::uint8_t size = 0;               ///< Bytes used in data.
    std::array<std::uint8_t, 8> data{};  ///< Payload.
    bool remote = false;  ///< Request without data; the drive answers with the same identifier.
};

/// Identifier of a command for a node (0 to 63).
constexpr std::uint32_t frameId(std::uint32_t node, Command command) {
    return node << 5U | static_cast<std::uint32_t>(command);
}

/// True for the reports of a drive, false for commands to it.
bool sentByDrive(std::uint32_t id);

/// Content of the cyclic heartbeat.
struct Heartbeat {
    std::uint32_t axis_error = 0;            ///< Error bits of the axis.
    AxisState state = AxisState::Undefined;  ///< What the axis is doing.
    bool subsystem_error = false;            ///< Motor, encoder or controller error flag.
};

/// Reads a heartbeat; empty if the frame is too short.
std::optional<Heartbeat> parseHeartbeat(const Frame& frame);

/// Content of the encoder report.
struct EncoderCount {
    std::int32_t shadow = 0;   ///< Count with full turns, since the drive started.
    std::int32_t in_turn = 0;  ///< Absolute count within the turn.
};

/// Reads an encoder report; empty if the frame is too short.
std::optional<EncoderCount> parseEncoderCount(const Frame& frame);

/// Reads the bus voltage [V]; empty if the frame is too short.
std::optional<double> parseBusVoltage(const Frame& frame);

/// Reads the measured motor current that makes torque [A]; empty if the frame is too short.
std::optional<double> parseMotorCurrent(const Frame& frame);

/// Asks an axis to change state.
Frame setAxisState(std::uint32_t node, AxisState state);

/// Chooses what an axis regulates, with inputs that act at once (INPUT_MODE_PASSTHROUGH).
Frame setControllerMode(std::uint32_t node, ControlMode mode);

/// Sets the torque input [N m].
Frame setInputTorque(std::uint32_t node, double torque);

/// Sets the speed input [turn/s] and the torque added to it [N m].
Frame setInputVelocity(std::uint32_t node, double velocity, double torque);

/**
 * @brief Sets the position input [turn], with the speed [turn/s] and torque [N m] added to it.
 *
 * The protocol sends the last two as 16-bit integers in thousandths, so they end at 32.767.
 */
Frame setInputPosition(std::uint32_t node, double position, double velocity, double torque);

/// Disarms an axis and latches an error in it.
Frame estop(std::uint32_t node);

/// Asks the drive for a report, on firmware that does not send it by itself.
Frame request(std::uint32_t node, Command report);

/// Clears the errors of the drive.
Frame clearErrors(std::uint32_t node);

/// @name Messages from the drive's side, for its simulation
/// @{

/// Builds a heartbeat.
Frame heartbeat(std::uint32_t node, const Heartbeat& content);
/// Builds an encoder report.
Frame encoderCount(std::uint32_t node, const EncoderCount& count);
/// Builds a report of the motor current, wanted and measured [A].
Frame motorCurrent(std::uint32_t node, double wanted, double measured);
/// Builds a report of the bus voltage [V] and current [A].
Frame busVoltage(std::uint32_t node, double voltage, double current);
/// Reads the unsigned number that starts at a byte of the payload.
std::uint32_t readNumber(const Frame& frame, std::size_t offset);
/// Reads the 32-bit float that starts at a byte of the payload.
double readFloat(const Frame& frame, std::size_t offset);
/// Reads the signed 16-bit number in thousandths that starts at a byte of the payload.
double readThousandths(const Frame& frame, std::size_t offset);
/// @}

}  // namespace pendulum::hw::can
