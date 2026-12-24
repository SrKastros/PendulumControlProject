#include "pendulum/pid.hpp"

#include <algorithm>

#include "validation.hpp"

namespace pendulum {

PidGains designPid(const LinearModel<2, 1>& continuous, const PidPoles& poles) {
    detail::requirePositive(poles.natural_frequency, "natural_frequency");
    detail::requirePositive(poles.damping_ratio, "damping_ratio");
    detail::requireNonNegative(poles.integral_pole, "integral_pole");

    const double wn = poles.natural_frequency;
    const double pair = 2.0 * poles.damping_ratio * wn;
    const double p = poles.integral_pole;
    const double input_gain = continuous.b(1, 0);

    PidGains gains{};
    gains.derivative = (pair + p + continuous.a(1, 1)) / input_gain;
    gains.proportional = (wn * wn + pair * p + continuous.a(1, 0)) / input_gain;
    gains.integral = wn * wn * p / input_gain;
    return gains;
}

PidController::PidController(const PidGains& gains, const Equilibrium<2, 1>& target,
                             const TorqueLimits<1>& limits, double period)
    : gains_(gains), target_(target), limits_(limits), period_(period) {
    detail::requireNonNegative(gains.proportional, "proportional gain");
    detail::requireNonNegative(gains.integral, "integral gain");
    detail::requireNonNegative(gains.derivative, "derivative gain");
    detail::requirePositive(period, "period");
    limits_.validate();
}

Vector<1> PidController::compute(const Vector<2>& state) {
    const Vector<2> error = -stateError<2>(state, target_.state);
    const Vector<1> demand(target_.input(0) + gains_.proportional * error(0) +
                           gains_.derivative * error(1) + integral_torque_);
    const Vector<1> torque = limits_.clamp(demand);

    const double excess = demand(0) - torque(0);
    const bool winding_up = excess * error(0) > 0.0;
    if (!winding_up) {
        integral_torque_ = std::clamp(integral_torque_ + gains_.integral * error(0) * period_,
                                      -limits_.max(0), limits_.max(0));
    }
    return torque;
}

void PidController::reset() { integral_torque_ = 0.0; }

}  // namespace pendulum
