#include "pendulum/controllers.hpp"

#include <stdexcept>
#include <utility>

#include "pendulum/cascade_controller.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/neural_policy.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/policy_controller.hpp"
#include "pendulum/tracking_controller.hpp"

namespace pendulum {

const std::vector<std::string>& controllerNames() {
    static const std::vector<std::string> names = {"pid", "mpc", "neural", "cascade", "rl"};
    return names;
}

std::unique_ptr<Controller> makeController(const std::string& name, const Rig& rig,
                                           const ControllerOptions& options) {
    // Three poles at this place return about as fast as the two of the MPC at its bandwidth.
    constexpr double kPidBandwidth = 20.0;
    constexpr double kDisturbanceGain = 0.1;

    const DoublePendulum model(rig.pendulum);
    if (name == "cascade") {
        return std::make_unique<CascadeController>(model, rig.torque_limits, options.period);
    }
    if (name == "rl") {
        return std::make_unique<PolicyController>(PolicyNetwork::load(options.rl_policy_file),
                                                  rig.torque_limits, options.period);
    }
    std::unique_ptr<FeedbackLaw> law;
    double disturbance_gain = kDisturbanceGain;
    if (name == "pid") {
        law = std::make_unique<PidLaw>(model, kPidBandwidth, options.period);
        disturbance_gain = 0.0;  // Its integral does this work.
    } else if (name == "mpc") {
        law = std::make_unique<MpcLaw>(model,
                                       trackingCost(model, rig.torque_limits, kTrackingBandwidth));
    } else if (name == "neural") {
        law = std::make_unique<NeuralLaw>(NeuralPolicy::load(options.policy_file));
    } else {
        throw std::invalid_argument("unknown controller '" + name +
                                    "', expected pid, mpc, neural, cascade or rl");
    }
    return std::make_unique<TrackingController>(model, std::move(law), rig.torque_limits,
                                                options.period, disturbance_gain);
}

}  // namespace pendulum
