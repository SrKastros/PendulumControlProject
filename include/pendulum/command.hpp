/**
 * @file command.hpp
 * @brief The one command that every algorithm sends, on every simulator and on the real drive.
 */
#pragma once

#include <cstdint>

#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief What the drive regulates. The numbers are those of the ODrive firmware 0.5.
 *
 * | Mode | The drive follows | Added on top |
 * | --- | --- | --- |
 * | Torque | JointCommand::torque | nothing |
 * | Velocity | JointCommand::velocity | torque |
 * | Position | JointCommand::position | velocity and torque |
 */
enum class ControlMode : std::uint8_t { Torque = 1, Velocity = 2, Position = 3 };

/// Short name of a mode: "torque", "velocity" or "position".
constexpr const char* controlModeName(ControlMode mode) {
    switch (mode) {
        case ControlMode::Torque:
            return "torque";
        case ControlMode::Velocity:
            return "velocity";
        case ControlMode::Position:
            return "position";
    }
    return "unknown";
}

/**
 * @brief Command for both joints during one control period.
 *
 * All values are in SI units at the links, with absolute angles: zero hanging down, positive
 * counter-clockwise, full turns kept. hw::CanDrive turns it into the messages of the ODrive, and
 * every simulator receives the same messages, so an algorithm never knows which one it drives.
 */
struct JointCommand {
    ControlMode mode = ControlMode::Torque;  ///< Used by both motors.
    Vector<2> position = Vector<2>::Zero();  ///< Wanted angles [rad]; Position mode only.
    Vector<2> velocity = Vector<2>::Zero();  ///< Wanted speeds [rad/s]; not in Torque mode.
    Vector<2> torque = Vector<2>::Zero();    ///< Torque at each link [N m]; in every mode.

    /// Torque command.
    static JointCommand ofTorque(const Vector<2>& torque) {
        JointCommand command;
        command.torque = torque;
        return command;
    }

    /// Speed command, with an optional torque that the drive adds.
    static JointCommand ofVelocity(const Vector<2>& velocity,
                                   const Vector<2>& torque = Vector<2>::Zero()) {
        return {ControlMode::Velocity, Vector<2>::Zero(), velocity, torque};
    }

    /// Angle command, with an optional speed and torque that the drive adds.
    static JointCommand ofPosition(const Vector<2>& position,
                                   const Vector<2>& velocity = Vector<2>::Zero(),
                                   const Vector<2>& torque = Vector<2>::Zero()) {
        return {ControlMode::Position, position, velocity, torque};
    }

    /// False if any value is NaN or infinite.
    bool allFinite() const {
        return position.allFinite() && velocity.allFinite() && torque.allFinite();
    }
};

}  // namespace pendulum
