/**
 * @file coordinates.hpp
 * @brief Map the serial hinge coordinates of a physics engine to the absolute link coordinates.
 */
#pragma once

#include "pendulum/types.hpp"

namespace pendulum::sim {

/// (shoulder, relative elbow) to absolute angles, rates or accelerations. Keep whole turns.
inline Vector<2> absoluteLinks(const Vector<2>& joints) {
    return {joints(0), joints(0) + joints(1)};
}

/// Inverse of absoluteLinks().
inline Vector<2> serialJoints(const Vector<2>& links) { return {links(0), links(1) - links(0)}; }

/// Transpose of the velocity map, so power is unchanged. The MJCF tendon does this itself.
inline Vector<2> serialTorques(const Vector<2>& links) { return {links(0) + links(1), links(1)}; }

}  // namespace pendulum::sim
