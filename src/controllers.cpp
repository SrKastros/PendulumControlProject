#include "pendulum/controllers.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "pendulum/mpc.hpp"
#include "pendulum/neural_policy.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/swing_up.hpp"

namespace pendulum {
namespace {

/// Costs relative to full torque, so a new motor keeps the tuning: full torque costs as much as
/// 10 degrees or 2 rad/s. Heavier weights would turn encoder noise into torque noise.
QuadraticCost<4, 1> balanceCost(const Rig& rig) {
    QuadraticCost<4, 1> cost;
    cost.q = Vector<4>(33.0, 33.0, 0.25, 0.25).asDiagonal();
    cost.r << 1.0 / (rig.torque_limits.max(0) * rig.torque_limits.max(0));
    return cost;
}

/**
 * Adds the torque that the dry friction of the shoulder is expected to take.
 *
 * Without it the shoulder sticks, the lower link starts to fall, and both sway for ever by a few
 * degrees. A part of the expected friction is left out, because too much makes the shoulder shake.
 */
class FrictionCompensation final : public Controller<4, 1> {
  public:
    FrictionCompensation(std::unique_ptr<Controller<4, 1>> inner, const Rig& rig)
        : inner_(std::move(inner)),
          torque_(0.8 * rig.pendulum.upper.coulomb_friction),
          limits_(rig.torque_limits) {}

    Vector<1> compute(const Vector<4>& state) override {
        constexpr double kSpeed = 0.1;  // Speed over which the compensation reverses [rad/s].
        const double friction = torque_ * std::tanh(state(2) / kSpeed);
        return limits_.clamp(inner_->compute(state) + Vector<1>(friction));
    }
    void reset() override { inner_->reset(); }

  private:
    std::unique_ptr<Controller<4, 1>> inner_;
    double torque_;
    TorqueLimits<1> limits_;
};

std::unique_ptr<Controller<4, 1>> makeBalance(const std::string& name, const Rig& rig,
                                              const ControllerOptions& options) {
    const auto upright = DoublePendulum::upright();
    if (name == "pid") {
        constexpr double kIntegralCost = 40.0;
        const auto linear = DoublePendulum(rig.pendulum).linearize(upright.state, upright.input);
        return std::make_unique<PidController>(
            designPid(linear, balanceCost(rig), kIntegralCost, options.period), upright,
            rig.torque_limits, options.period);
    }
    if (name == "mpc") {
        return makeMpc(rig, options.period);
    }
    if (name == "neural") {
        return std::make_unique<PolicyController<4, 1>>(NeuralPolicy::load(options.policy_file),
                                                        upright, rig.torque_limits);
    }
    throw std::invalid_argument("unknown controller '" + name + "', expected pid, mpc or neural");
}

}  // namespace

const std::vector<std::string>& controllerNames() {
    static const std::vector<std::string> names = {"pid", "mpc", "neural"};
    return names;
}

std::unique_ptr<Controller<4, 1>> makeMpc(const Rig& rig, double period, double disturbance_gain) {
    constexpr int kHorizon = 50;
    const auto upright = DoublePendulum::upright();
    const auto linear = DoublePendulum(rig.pendulum).linearize(upright.state, upright.input);
    return std::make_unique<MpcController<4, 1, kHorizon>>(
        discretize(linear, period), balanceCost(rig), upright, rig.torque_limits, disturbance_gain);
}

std::unique_ptr<Controller<4, 1>> makeController(const std::string& name, const Rig& rig,
                                                 const ControllerOptions& options) {
    std::unique_ptr<Controller<4, 1>> balance =
        std::make_unique<FrictionCompensation>(makeBalance(name, rig, options), rig);
    if (options.swing_up_file.empty()) {
        return balance;
    }
    const DoublePendulum model(rig.pendulum);
    SwingUpPlan plan = SwingUpPlan::load(options.swing_up_file, model);
    if (plan.period() != options.period) {
        throw std::invalid_argument("the swing-up plan was made for another control period");
    }
    return std::make_unique<SwingUpController>(model, std::move(plan), std::move(balance),
                                               rig.torque_limits);
}

}  // namespace pendulum
