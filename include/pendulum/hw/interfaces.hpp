/// @file interfaces.hpp
/// @brief Hardware boundary. The real and the simulated rig both implement these.
#pragma once

#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// @brief Drive of both motors. Implementations must never block and never resend an old command.
class MotorDrive {
  public:
    virtual ~MotorDrive() = default;
    /// Returns the newest feedback without waiting.
    virtual DriveFeedback feedback() = 0;
    /// Sends one command to both axes. This is the only path that may transmit to the drive.
    virtual void send(const DriveCommand& command) = 0;
};

/// @brief Second contact of the stop button. The first one cuts the motor supply by itself.
class EstopContact {
  public:
    virtual ~EstopContact() = default;
    /// True only while the button is released.
    virtual bool released() = 0;
};

}  // namespace pendulum::hw
