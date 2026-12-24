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
    double period = 0.002;      ///< Control period [s].
    std::string swing_up_file;  ///< Swing-up plan; empty to balance only.
    std::string policy_file;    ///< Weights of the neural network; only "neural" needs it.
};

/// Names that makeController() accepts: pid, mpc and neural.
const std::vector<std::string>& controllerNames();

/**
 * @brief Builds a tuned controller that brings both links upright and holds them there.
 *
 * Simulation, the MuJoCo check and the real rig all use this function, so they run the same
 * controllers with the same tuning.
 *
 * | Name | Balances with |
 * | --- | --- |
 * | `pid` | PID on the shoulder and PD on the lower link |
 * | `mpc` | Predicts 50 periods ahead and respects the torque limit |
 * | `neural` | Neural network trained to imitate the MPC |
 *
 * All follow the same planned swing-up first, if there is one.
 *
 * @throws std::invalid_argument if the name is unknown or an option is not valid.
 * @throws std::runtime_error if a file cannot be read.
 */
std::unique_ptr<Controller<4, 1>> makeController(const std::string& name, const Rig& rig,
                                                 const ControllerOptions& options);

/**
 * @brief Builds the MPC that `mpc` and the training of the network share.
 * @param rig              Rig parameters and torque limits.
 * @param period           Control period [s].
 * @param disturbance_gain Gain of the disturbance estimate; zero makes the MPC memoryless.
 */
std::unique_ptr<Controller<4, 1>> makeMpc(const Rig& rig, double period,
                                          double disturbance_gain = 0.01);

}  // namespace pendulum
