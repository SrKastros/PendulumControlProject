/// @file interfaces.hpp
/// @brief Hardware boundary. The real and the simulated rig both implement these.
#pragma once

#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// @brief Motor drive. Implementations must never block and never resend an old command.
class MotorDrive {
  public:
    virtual ~MotorDrive() = default;
    /// Returns the newest feedback without waiting.
    virtual DriveFeedback feedback() = 0;
    /// Sends one action. This is the only path that may transmit to the drive.
    virtual void send(DriveAction action, double torque) = 0;
};

/// @brief Encoder of the elbow, read directly by the Raspberry Pi.
class ElbowEncoder {
  public:
    virtual ~ElbowEncoder() = default;
    /// Takes one reading; ElbowSample::valid tells whether it can be used.
    virtual ElbowSample read() = 0;
};

/// @brief Auxiliary contact of the emergency stop button.
class EstopContact {
  public:
    virtual ~EstopContact() = default;
    /// True only while the button is released and the wire is intact.
    virtual bool closed() = 0;
};

}  // namespace pendulum::hw
