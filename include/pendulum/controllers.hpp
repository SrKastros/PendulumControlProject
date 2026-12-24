/**
 * @file controllers.hpp
 * @brief The four ready-to-use controllers of the single pendulum, by name.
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
    double period = 0.002;       ///< Control period [s].
    double swing_torque = 0.10;  ///< Largest torque of the swing-up before the catch [N m].
    std::string policy_file;     ///< Weights of the neural network; only "neural" needs it.
};

/// Names that makeController() accepts: pid, mpc, neural and swingup.
const std::vector<std::string>& controllerNames();

/**
 * @brief Builds a tuned controller that brings the link upright and holds it there.
 *
 * Simulation, the MuJoCo check and the real rig all use this function, so they run the same
 * controllers with the same tuning.
 *
 * | Name | Method |
 * | --- | --- |
 * | `pid` | PID with poles placed at 12 rad/s |
 * | `mpc` | Predicts 50 periods ahead and respects the torque limit |
 * | `neural` | Neural network trained to imitate the MPC |
 * | `swingup` | Pumps energy with a small torque, then lets the MPC catch the link |
 *
 * @throws std::invalid_argument if the name is unknown or an option is not valid.
 * @throws std::runtime_error if the policy file cannot be read.
 */
std::unique_ptr<Controller<2, 1>> makeController(const std::string& name, const Rig& rig,
                                                 const ControllerOptions& options);

/**
 * @brief Builds the MPC that `mpc`, `swingup` and the training of the network share.
 * @param rig              Rig parameters and torque limits.
 * @param period           Control period [s].
 * @param disturbance_gain Gain of the disturbance estimate; zero makes the MPC memoryless.
 */
std::unique_ptr<Controller<2, 1>> makeMpc(const Rig& rig, double period,
                                          double disturbance_gain = 0.05);

}  // namespace pendulum
