#include "pendulum/swing_up.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "validation.hpp"

namespace pendulum {
namespace {

constexpr double kEnergyBand = 0.05;   // Share of the top energy over which the torque fades.
constexpr double kRestSpeed = 0.05;    // Below this speed the link gets a fixed push [rad/s].
constexpr double kCatchShare = 0.7;    // Share of the reachable range used to catch the link.
constexpr double kLargestReach = 0.6;  // The linear model is good up to about here [rad].

}  // namespace

SwingUpController::SwingUpController(const SinglePendulum& model,
                                     std::unique_ptr<Controller<2, 1>> balance, double swing_torque,
                                     const TorqueLimits<1>& limits)
    : model_(model),
      balance_(std::move(balance)),
      swing_torque_(swing_torque),
      limits_(limits),
      top_energy_(model.energy({kPi, 0.0})),
      fall_rate_(std::sqrt(model.gravityTorque() / model.inertia())),
      reach_(0.0) {
    limits_.validate();
    detail::requirePositive(swing_torque, "swing_torque");
    if (!balance_) {
        throw std::invalid_argument("balance controller must not be empty");
    }
    if (swing_torque <= model.parameters().coulomb_friction) {
        throw std::invalid_argument("swing_torque must exceed the Coulomb friction");
    }
    reach_ = std::min(limits_.max(0) / model.gravityTorque(), kLargestReach);
}

Vector<1> SwingUpController::compute(const Vector<2>& state) {
    const double error = wrapAngle(state(0) - kPi);
    const double falling = std::abs(error + state(1) / fall_rate_);
    if (balancing_ && falling > reach_) {
        balancing_ = false;
    } else if (!balancing_ && falling < kCatchShare * reach_ && std::abs(error) < reach_) {
        balancing_ = true;
        balance_->reset();
    }
    if (balancing_) {
        return balance_->compute(state);
    }

    const double missing = (top_energy_ - model_.energy(state)) / (kEnergyBand * top_energy_);
    const double direction = state(1) >= -kRestSpeed ? 1.0 : -1.0;
    return limits_.clamp(Vector<1>(swing_torque_ * std::clamp(missing, -1.0, 1.0) * direction));
}

void SwingUpController::reset() {
    balancing_ = false;
    balance_->reset();
}

}  // namespace pendulum
