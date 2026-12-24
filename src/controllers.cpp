#include "pendulum/controllers.hpp"

#include <stdexcept>
#include <utility>

#include "pendulum/mpc.hpp"
#include "pendulum/neural_policy.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/swing_up.hpp"

namespace pendulum {

const std::vector<std::string>& controllerNames() {
    static const std::vector<std::string> names = {"pid", "mpc", "neural", "swingup"};
    return names;
}

std::unique_ptr<Controller<2, 1>> makeMpc(const Rig& rig, double period, double disturbance_gain) {
    constexpr int kHorizon = 50;
    const SinglePendulum model(rig.pendulum);
    const auto upright = model.equilibriumAt(kPi);
    QuadraticCost<2, 1> cost;
    // Costs relative to full torque, so a new motor keeps the tuning: full torque costs as much as
    // 10 degrees or 2 rad/s. Heavier weights would turn encoder noise into torque noise.
    cost.q = Vector<2>(33.0, 0.22).asDiagonal();
    cost.r << 1.0 / (rig.torque_limits.max(0) * rig.torque_limits.max(0));
    return std::make_unique<MpcController<2, 1, kHorizon>>(
        discretize(model.linearize(upright), period), cost, upright, rig.torque_limits,
        disturbance_gain);
}

std::unique_ptr<Controller<2, 1>> makeController(const std::string& name, const Rig& rig,
                                                 const ControllerOptions& options) {
    const SinglePendulum model(rig.pendulum);
    const auto upright = model.equilibriumAt(kPi);
    if (name == "pid") {
        const PidPoles poles{12.0, 0.9, 2.0};
        return std::make_unique<PidController>(designPid(model.linearize(upright), poles), upright,
                                               rig.torque_limits, options.period);
    }
    if (name == "mpc") {
        return makeMpc(rig, options.period);
    }
    if (name == "neural") {
        return std::make_unique<PolicyController<2, 1>>(NeuralPolicy::load(options.policy_file),
                                                        upright, rig.torque_limits);
    }
    if (name == "swingup") {
        return std::make_unique<SwingUpController>(model, makeMpc(rig, options.period),
                                                   options.swing_share * rig.torque_limits.max(0),
                                                   rig.torque_limits);
    }
    throw std::invalid_argument("unknown controller '" + name +
                                "', expected pid, mpc, neural or swingup");
}

}  // namespace pendulum
