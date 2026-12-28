/**
 * @file types.hpp
 * @brief Vector types, angle handling and motor limits shared by the whole library.
 */
#pragma once

#include <Eigen/Core>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace pendulum {

/// Standard gravity [m/s^2].
inline constexpr double kGravity = 9.80665;

/// Pi.
inline constexpr double kPi = std::numbers::pi;

/// Fixed-size column vector.
template <int N>
using Vector = Eigen::Matrix<double, N, 1>;

/// Fixed-size matrix.
template <int R, int C>
using Matrix = Eigen::Matrix<double, R, C>;

/**
 * @brief Wraps an angle to [-pi, pi].
 * @param angle Angle [rad].
 */
inline double wrapAngle(double angle) { return std::remainder(angle, 2.0 * kPi); }

/// Symmetric torque limits, one per motor [N m].
template <int NU>
struct TorqueLimits {
    Vector<NU> max;  ///< Largest torque magnitude of each motor; positive.

    /// @throws std::invalid_argument if a limit is not a positive finite number.
    void validate() const {
        if (!max.allFinite() || (max.array() <= 0.0).any()) {
            throw std::invalid_argument("torque limits must be positive and finite");
        }
    }

    /// Clamps a torque command to the limits.
    Vector<NU> clamp(const Vector<NU>& torque) const { return torque.cwiseMax(-max).cwiseMin(max); }
};

}  // namespace pendulum
