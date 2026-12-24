#include "pendulum/pid.hpp"

#include <cmath>
#include <stdexcept>

#include "validation.hpp"

namespace pendulum {

PidGains designPid(const LinearModel<4, 1>& model, const QuadraticCost<4, 1>& cost,
                   double integral_cost, double period) {
    detail::requirePositive(integral_cost, "integral_cost");
    LinearModel<5, 1> extended;
    extended.a.setZero();
    extended.a.topLeftCorner<4, 4>() = model.a;
    extended.a(4, 0) = 1.0;
    extended.b << model.b, 0.0;
    QuadraticCost<5, 1> extended_cost;
    extended_cost.q.setZero();
    extended_cost.q.topLeftCorner<4, 4>() = cost.q;
    extended_cost.q(4, 4) = integral_cost;
    extended_cost.r = cost.r;
    const LinearModel<5, 1> discrete = discretize(extended, period);
    const Matrix<1, 5> k = lqrGain(discrete, extended_cost, solveDare(discrete, extended_cost));
    return {k(0), k(4), k(2), k(1), k(3)};
}

PidController::PidController(const PidGains& gains, const Equilibrium<4, 1>& target,
                             const TorqueLimits<1>& limits, double period)
    : gains_(gains), target_(target), limits_(limits), period_(period) {
    limits_.validate();
    detail::requirePositive(period, "period");
    for (const double gain :
         {gains.shoulder_proportional, gains.shoulder_integral, gains.shoulder_derivative,
          gains.elbow_proportional, gains.elbow_derivative}) {
        if (!std::isfinite(gain)) {
            throw std::invalid_argument("PID gains must be finite");
        }
    }
}

Vector<1> PidController::compute(const Vector<4>& state) {
    const Vector<4> error = stateError<4>(state, target_.state);
    const double wanted =
        target_.input(0) -
        (gains_.shoulder_proportional * error(0) + gains_.shoulder_integral * integral_ +
         gains_.shoulder_derivative * error(2) + gains_.elbow_proportional * error(1) +
         gains_.elbow_derivative * error(3));
    const Vector<1> torque = limits_.clamp(Vector<1>(wanted));
    // Anti-windup: the integral stops while the motor is at its limit.
    if (torque(0) == wanted) {
        integral_ += period_ * error(0);
    }
    return torque;
}

}  // namespace pendulum
