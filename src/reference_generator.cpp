#include "pendulum/reference_generator.hpp"

#include <algorithm>
#include <cmath>

#include "validation.hpp"

namespace pendulum {

ReferenceGenerator::ReferenceGenerator(double period, const MotionLimits& limits)
    : period_(period), limits_(limits) {
    detail::requirePositive(period, "period");
    detail::requirePositive(limits.speed, "motion speed");
    detail::requirePositive(limits.acceleration, "motion acceleration");
}

void ReferenceGenerator::reset(const Vector<4>& state) {
    reference_.angle = state.head<2>();
    reference_.rate = state.tail<2>().cwiseMax(-limits_.speed).cwiseMin(limits_.speed);
    reference_.acceleration.setZero();
    for (int i = 0; i < 2; ++i) {
        // Where the link would stop if it braked now.
        const double rate = reference_.rate(i);
        goals_.at(static_cast<std::size_t>(i)) = {
            false, reference_.angle(i) + 0.5 * rate * std::abs(rate) / limits_.acceleration};
    }
}

void ReferenceGenerator::moveTo(int link, double angle) {
    const double from = reference_.angle(link);
    goals_.at(static_cast<std::size_t>(link)) = {false, from + wrapAngle(angle - from)};
}

void ReferenceGenerator::spin(int link, double rate) {
    goals_.at(static_cast<std::size_t>(link)) = {true,
                                                 std::clamp(rate, -limits_.speed, limits_.speed)};
}

const Reference& ReferenceGenerator::step() {
    const double change = limits_.acceleration * period_;
    for (int i = 0; i < 2; ++i) {
        const Goal& goal = goals_.at(static_cast<std::size_t>(i));
        double& angle = reference_.angle(i);
        double& rate = reference_.rate(i);
        double wanted = goal.value;
        if (!goal.spinning) {
            const double left = goal.value - angle;
            if (std::abs(left) <= change * period_ && std::abs(rate) <= change) {
                angle = goal.value;
                rate = 0.0;
                reference_.acceleration(i) = 0.0;
                continue;
            }
            // Fastest speed from which steps of this length can still brake in the way left.
            const double half = 0.5 * change;
            const double brake =
                std::sqrt(half * half + 2.0 * limits_.acceleration * std::abs(left)) - half;
            wanted = std::copysign(std::min(brake, limits_.speed), left);
        }
        const double next = rate + std::clamp(wanted - rate, -change, change);
        reference_.acceleration(i) = (next - rate) / period_;
        angle += 0.5 * (rate + next) * period_;
        rate = next;
    }
    return reference_;
}

bool ReferenceGenerator::resting() const {
    for (int i = 0; i < 2; ++i) {
        const Goal& goal = goals_.at(static_cast<std::size_t>(i));
        if (goal.spinning || reference_.angle(i) != goal.value || reference_.rate(i) != 0.0) {
            return false;
        }
    }
    return true;
}

}  // namespace pendulum
