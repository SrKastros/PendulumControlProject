/**
 * @file backend.hpp
 * @brief The simulated and the real rig, seen the same way by the program.
 */
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "pendulum/hw/drive_config.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::rig {

/// Supplies the devices and the clock of one rig.
class Backend {
  public:
    virtual ~Backend() = default;

    virtual hw::MotorDrive& drive() = 0;    ///< Drive of both motors.
    virtual hw::EstopContact& estop() = 0;  ///< Stop button.
    virtual hw::Micros now() = 0;           ///< Time for ControlLoop::cycle().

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

/// Names that makeBackend() accepts in this build: sim, link and odrive, and mujoco if it is there.
const std::vector<std::string>& backendNames();

/**
 * @brief Builds a backend by name. Both links hang down at first in every simulation.
 *
 * | Name | Links | Drive | CAN frames travel |
 * | --- | --- | --- | --- |
 * | `sim` | Equations of the model | hw::CanDrive and sim::OdriveModel | In memory |
 * | `mujoco` | MuJoCo | The same | In memory |
 * | `link` | Gazebo, Isaac Lab or another process | The same | Over UDP, see sim/link.hpp |
 * | `odrive` | Real | hw::CanDrive and the real ODrive | On the CAN bus |
 *
 * @throws std::invalid_argument if the name is unknown.
 * @throws std::system_error if a device is missing.
 * @throws std::runtime_error if a simulator cannot be used.
 */
std::unique_ptr<Backend> makeBackend(const std::string& name, const Rig& rig,
                                     const hw::RigConfig& config, std::uint16_t link_port);

}  // namespace pendulum::rig
