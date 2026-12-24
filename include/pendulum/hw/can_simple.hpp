/**
 * @file can_simple.hpp
 * @brief Messages of the ODrive 0.5 "CAN Simple" protocol, without any I/O.
 *
 * Layouts follow docs/can-protocol.rst and Firmware/communication/can/can_simple.cpp at the tag
 * fw-v0.5.6. Version 0.5.1 uses the same layouts. All fields are little-endian.
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "pendulum/hw/types.hpp"

namespace pendulum::hw::can {

/// Command numbers, the lower five bits of the identifier.
enum class Command : std::uint8_t {
    Heartbeat = 0x001,
    Estop = 0x002,
    SetAxisState = 0x007,
    EncoderCount = 0x00A,
    SetInputTorque = 0x00E,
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

/// Reads the encoder count within one turn; empty if the frame is too short.
std::optional<std::int32_t> parseCountInTurn(const Frame& frame);

/// Reads the bus voltage [V]; empty if the frame is too short.
std::optional<double> parseBusVoltage(const Frame& frame);

/// Asks an axis to change state.
Frame setAxisState(std::uint32_t node, AxisState state);

/// Sets the torque input [N m].
Frame setInputTorque(std::uint32_t node, double torque);

/// Disarms an axis and latches an error in it.
Frame estop(std::uint32_t node);

/// Asks the drive for a report, on firmware that does not send it by itself.
Frame request(std::uint32_t node, Command report);

/// Clears the errors of the drive.
Frame clearErrors(std::uint32_t node);

}  // namespace pendulum::hw::can
