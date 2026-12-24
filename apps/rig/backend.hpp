/**
 * @file backend.hpp
 * @brief The simulated and the real rig, seen the same way by the program.
 */
#pragma once

#include <memory>
#include <string>

#include "pendulum/hw/drive_config.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::rig {

/// Supplies the devices and the clock of one rig.
class Backend {
  public:
    virtual ~Backend() = default;

    virtual hw::MotorDrive& drive() = 0;           ///< Motor drive.
    virtual hw::ElbowEncoder& elbowEncoder() = 0;  ///< Encoder of the elbow.
    virtual hw::EstopContact& estop() = 0;         ///< Stop button.
    virtual hw::Micros now() = 0;                  ///< Time for ControlLoop::cycle().

    /// Runs after each cycle; the simulation moves the links here.
    virtual void afterCycle(hw::Micros period) = 0;

    /**
     * @brief Requests a simulated event such as "push" or "cut_can". Any thread.
     * @return False if the name is unknown or the rig is real.
     */
    virtual bool act(const std::string& name) = 0;

    /// True for real hardware.
    virtual bool real() const = 0;
};

/// Simulated rig with the firmware of the drive file. Both links hang down at first.
std::unique_ptr<Backend> makeSimulation(const Rig& rig, const hw::RigConfig& config);

/// The real rig. @throws std::system_error if a device is missing.
std::unique_ptr<Backend> makeHardware(const hw::RigConfig& config);

}  // namespace pendulum::rig
