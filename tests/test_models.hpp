/**
 * @file test_models.hpp
 * @brief Parameter sets shared by the tests.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::test {

inline constexpr double kPeriod = 0.004;
inline constexpr double kDegree = kPi / 180.0;

/// Links that differ from the rig and from each other, so that swapped indices cannot cancel out.
inline DoublePendulumParameters links() {
    DoublePendulumParameters p{};
    p.upper = {0.40, 0.11, 2.0e-3, 4.0e-4, 3.0e-3, 0.02};
    p.lower = {0.15, 0.17, 1.1e-3, 7.0e-4, 1.0e-3, 0.01};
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

}  // namespace pendulum::test
