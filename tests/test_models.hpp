/**
 * @file test_models.hpp
 * @brief Parameter sets shared by the tests.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/single_pendulum.hpp"

namespace pendulum::test {

inline SinglePendulumParameters rigParameters() { return loadRig(PENDULUM_RIG_FILE).pendulum; }

inline SinglePendulumParameters withoutCoulomb() {
    SinglePendulumParameters p = rigParameters();
    p.coulomb_friction = 0.0;
    return p;
}

inline SinglePendulumParameters frictionless() {
    SinglePendulumParameters p = withoutCoulomb();
    p.viscous_friction = 0.0;
    return p;
}

/// Unequal links, so that swapped indices cannot cancel out.
inline DoublePendulumParameters doubleLinks() {
    DoublePendulumParameters p{};
    p.upper = {0.40, 0.11, 2.0e-3, 3.0e-3};
    p.lower = {0.15, 0.17, 1.1e-3, 1.0e-3};
    p.upper_length = 0.25;
    return p;
}

inline DoublePendulumParameters frictionlessDoubleLinks() {
    DoublePendulumParameters p = doubleLinks();
    p.upper.viscous_friction = 0.0;
    p.lower.viscous_friction = 0.0;
    return p;
}

}  // namespace pendulum::test
