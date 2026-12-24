/**
 * @file types.hpp
 * @brief Vector types, angle handling and motor limits shared by the whole library.
 */
#pragma once

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

namespace pendulum {

/// Standard gravity [m/s^2].
inline constexpr double kGravity = 9.80665;

/// Pi; C++17 has no standard constant.
inline constexpr double kPi = 3.14159265358979323846;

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

/**
 * @brief State error with the angles wrapped to the shortest way round.
 *
 * Every model orders its state as all the angles first, then all the rates, so the first half of
 * the vector is wrapped and the second half is a plain difference.
 *
 * @param state     Current state.
 * @param reference State to compare with.
 * @return `state - reference`, angles in [-pi, pi].
 */
template <int NX>
Vector<NX> stateError(const Vector<NX>& state, const Vector<NX>& reference) {
    static_assert(NX % 2 == 0, "state must be [angles, rates]");
    Vector<NX> error = state - reference;
    for (int i = 0; i < NX / 2; ++i) {
        error(i) = wrapAngle(error(i));
    }
    return error;
}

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
