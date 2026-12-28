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
    double period = 0.004;    ///< Control period [s].
    std::string policy_file;  ///< Weights of the neural network; only "neural" needs it.
};

/// Speed at which the MPC, and the network trained on it, remove an error [rad/s].
inline constexpr double kTrackingBandwidth = 25.0;

/// Names that makeController() accepts: pid, mpc and neural.
const std::vector<std::string>& controllerNames();

/**
 * @brief Builds a tuned controller that makes both links follow a reference.
 *
 * Simulation, the MuJoCo check and the real rig all use this function, so they run the same
 * controllers with the same tuning. All three add the torque that the model needs for the motion.
 *
 * | Name | Removes errors with |
 * | --- | --- |
 * | `pid` | A PID loop per joint, with the coupling of the links taken out |
 * | `mpc` | A prediction of 0.1 s that respects the limits of both motors |
 * | `neural` | A neural network trained to imitate the MPC |
 *
 * @throws std::invalid_argument if the name is unknown or an option is not valid.
 * @throws std::runtime_error if a file cannot be read.
 */
std::unique_ptr<Controller> makeController(const std::string& name, const Rig& rig,
                                           const ControllerOptions& options);

}  // namespace pendulum
