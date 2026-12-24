/**
 * @file test_models.hpp
 * @brief Parameter sets shared by the tests.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::test {

inline constexpr double kPeriod = 0.002;
inline constexpr double kDegree = kPi / 180.0;

/// Links that differ from the rig and from each other, so that swapped indices cannot cancel out.
inline DoublePendulumParameters links() {
    DoublePendulumParameters p{};
    p.upper = {0.40, 0.11, 2.0e-3, 3.0e-3, 0.02};
    p.lower = {0.15, 0.17, 1.1e-3, 1.0e-3, 0.01};
    p.upper_length = 0.25;
    return p;
}

inline DoublePendulumParameters withoutDryFriction() {
    DoublePendulumParameters p = links();
    p.upper.coulomb_friction = 0.0;
    p.lower.coulomb_friction = 0.0;
    return p;
}

inline DoublePendulumParameters frictionless() {
    DoublePendulumParameters p = withoutDryFriction();
    p.upper.viscous_friction = 0.0;
    p.lower.viscous_friction = 0.0;
    return p;
}

/// Larger of the two angle errors from upright [rad].
inline double offUpright(const Vector<4>& state) {
    return stateError<4>(state, DoublePendulum::upright().state).head<2>().cwiseAbs().maxCoeff();
}

}  // namespace pendulum::test
