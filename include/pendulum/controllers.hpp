/**
 * @file controllers.hpp
 * @brief The ready-to-use controllers of the double pendulum, by name.
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/rig.hpp"

namespace pendulum {

/// Settings shared by every controller that makeController() builds.
struct ControllerOptions {
    double period = kControlPeriodSeconds;  ///< Control period [s].
    std::string policy_file;     ///< Weights of the imitation network; only "neural" needs it.
    std::string rl_policy_file;  ///< Policy trained by reinforcement learning; only "rl" needs it.
};

/// Speed at which the MPC, and the network trained on it, remove an error [rad/s].
inline constexpr double kTrackingBandwidth = 25.0;

/// Names that makeController() accepts: pid, mpc, neural, cascade and rl.
const std::vector<std::string>& controllerNames();

/**
 * @brief Builds a tuned controller that makes both links follow a reference.
 *
 * Every simulator and the real rig use this function, so they run the same controllers with the
 * same tuning. All but `rl` add the torque that the model needs for the motion.
 *
 * | Name | Command | Removes errors with |
 * | --- | --- | --- |
 * | `pid` | Torque | A PID loop per joint, with the coupling of the links taken out |
 * | `mpc` | Torque | A prediction of 0.1 s that respects the limits of both motors |
 * | `neural` | Torque | A neural network trained to imitate the MPC |
 * | `cascade` | Position | The loops inside the drive |
 * | `rl` | That of its file | A neural network trained by reinforcement learning |
 *
 * @throws std::invalid_argument if the name is unknown or an option is not valid.
 * @throws std::runtime_error if a file cannot be read.
 */
std::unique_ptr<Controller> makeController(const std::string& name, const Rig& rig,
                                           const ControllerOptions& options);

}  // namespace pendulum
