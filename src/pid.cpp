#include "pendulum/pid.hpp"

#include "validation.hpp"

namespace pendulum {

PidLaw::PidLaw(const DoublePendulum& model, double bandwidth, double period)
    : model_(model), bandwidth_(bandwidth), period_(period) {
    detail::requirePositive(bandwidth, "PID bandwidth");
    detail::requirePositive(period, "period");
}

Vector<2> PidLaw::correction(const TrackingProblem& problem) {
    const Vector<2> angle = problem.error.head<2>();
    const Vector<2> rate = problem.error.tail<2>();
    const double w = bandwidth_;
    // (s + w)^3 = s^3 + 3 w s^2 + 3 w^2 s + w^3
    const Vector<2> acceleration = -(3.0 * w * rate + 3.0 * w * w * angle + w * w * w * integral_);
    const double difference = problem.reference.angle(0) - problem.reference.angle(1);
    const Vector<2> wanted = model_.massMatrix(difference) * acceleration;
    const Vector<2> result = wanted.cwiseMax(problem.lower).cwiseMin(problem.upper);
    // Anti-windup: an integral stops while its motor is at the limit.
    for (int i = 0; i < 2; ++i) {
        if (result(i) == wanted(i)) {
            integral_(i) += period_ * angle(i);
        }
    }
    return result;
}

}  // namespace pendulum
