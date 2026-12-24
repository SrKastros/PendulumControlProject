/**
 * @file box_qp.hpp
 * @brief Small quadratic programs with bounds on every variable.
 */
#pragma once

#include <Eigen/Cholesky>
#include <cmath>

#include "pendulum/types.hpp"

namespace pendulum {

/// Result of solveBoxQp().
template <int N>
struct BoxQpResult {
    Vector<N> solution;      ///< Best point found; always inside the bounds.
    int iterations = 0;      ///< Newton iterations used.
    bool converged = false;  ///< True if the optimality conditions hold to the tolerance.
};

/**
 * @brief Minimises \f$\frac12 z^\top H z + g^\top z\f$ subject to `lower <= z <= upper`.
 *
 * Projected Newton method (Bertsekas, 1982). Variables held at a bound by the gradient are fixed,
 * a Newton step is taken in the others, and the result is projected back onto the bounds. It
 * allocates no memory and its work is bounded, so it suits a real-time loop.
 *
 * @param h     Symmetric positive definite matrix.
 * @param g     Linear term.
 * @param lower Lower bounds.
 * @param upper Upper bounds; not below `lower`.
 * @param start Initial guess; projected onto the bounds.
 */
template <int N>
BoxQpResult<N> solveBoxQp(const Matrix<N, N>& h, const Vector<N>& g, const Vector<N>& lower,
                          const Vector<N>& upper, const Vector<N>& start) {
    constexpr int kMaxIterations = 50;
    constexpr int kMaxHalvings = 30;
    constexpr double kArmijo = 1e-4;
    constexpr double kTolerance = 1e-9;

    const auto project = [&](const Vector<N>& z) -> Vector<N> {
        return z.cwiseMax(lower).cwiseMin(upper);
    };
    const double scale = 1.0 + g.template lpNorm<Eigen::Infinity>();

    BoxQpResult<N> result;
    Vector<N>& z = result.solution;
    z = project(start);

    for (; result.iterations < kMaxIterations; ++result.iterations) {
        const Vector<N> gradient = h * z + g;
        // Optimal when a unit gradient step, projected onto the bounds, does not move the point.
        const Vector<N> residual = z - project(z - gradient);
        if (residual.template lpNorm<Eigen::Infinity>() <= kTolerance * scale) {
            result.converged = true;
            return result;
        }

        Matrix<N, N> reduced = h;
        Vector<N> rhs = -gradient;
        for (int i = 0; i < N; ++i) {
            const bool fixed =
                (z(i) <= lower(i) && gradient(i) > 0.0) || (z(i) >= upper(i) && gradient(i) < 0.0);
            if (fixed) {
                reduced.row(i).setZero();
                reduced.col(i).setZero();
                reduced(i, i) = 1.0;
                rhs(i) = 0.0;
            }
        }
        const Vector<N> direction = reduced.llt().solve(rhs);

        double step = 1.0;
        bool improved = false;
        for (int i = 0; i < kMaxHalvings && !improved; ++i, step *= 0.5) {
            const Vector<N> change = project(z + step * direction) - z;
            const double slope = gradient.dot(change);
            const double decrease = slope + 0.5 * change.dot(h * change);
            if (slope < 0.0 && decrease <= kArmijo * slope) {
                z += change;
                improved = true;
            }
        }
        if (!improved) {
            return result;
        }
        z = project(z);
    }
    return result;
}

}  // namespace pendulum
