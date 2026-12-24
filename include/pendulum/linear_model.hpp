/**
 * @file linear_model.hpp
 * @brief Linear models: discretisation, numerical Jacobians and the Riccati equation.
 */
#pragma once

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unsupported/Eigen/MatrixFunctions>

#include "pendulum/types.hpp"

namespace pendulum {

/// A state and the constant torque that holds it still: `f(state, input) = 0`.
template <int NX, int NU>
struct Equilibrium {
    Vector<NX> state;  ///< Equilibrium state; the rates are zero.
    Vector<NU> input;  ///< Torque that balances gravity there [N m].
};

/**
 * @brief Linear model in deviations from an equilibrium.
 *
 * Continuous time: \f$\delta\dot x = A\,\delta x + B\,\delta u\f$.
 * Discrete time: \f$\delta x_{k+1} = A\,\delta x_k + B\,\delta u_k\f$.
 */
template <int NX, int NU>
struct LinearModel {
    Matrix<NX, NX> a;  ///< State matrix.
    Matrix<NX, NU> b;  ///< Input matrix.
};

/**
 * @brief Exact discretisation for an input held constant over each period (zero-order hold).
 *
 * Uses the exponential of the augmented matrix
 * \f$\exp\left(\begin{bmatrix}A&B\\0&0\end{bmatrix}T\right)\f$.
 *
 * @param continuous Continuous-time model.
 * @param period     Control period T [s].
 * @throws std::invalid_argument if the period is not positive.
 */
template <int NX, int NU>
LinearModel<NX, NU> discretize(const LinearModel<NX, NU>& continuous, double period) {
    if (!(period > 0.0) || !std::isfinite(period)) {
        throw std::invalid_argument("period must be positive");
    }
    Matrix<NX + NU, NX + NU> augmented = Matrix<NX + NU, NX + NU>::Zero();
    augmented.template topLeftCorner<NX, NX>() = continuous.a * period;
    augmented.template topRightCorner<NX, NU>() = continuous.b * period;
    const Matrix<NX + NU, NX + NU> exponential = augmented.exp();
    return {exponential.template topLeftCorner<NX, NX>(),
            exponential.template topRightCorner<NX, NU>()};
}

/**
 * @brief Jacobians of a nonlinear model by central differences.
 *
 * Slower and less accurate than the analytic Model::linearize; it exists to check it.
 *
 * @param model Any model with `derivative(state, input)`.
 * @param point Point to linearise about.
 * @param step  Perturbation size.
 */
template <typename Model>
LinearModel<Model::kStates, Model::kInputs> numericalLinearization(
    const Model& model, const Equilibrium<Model::kStates, Model::kInputs>& point,
    double step = 1e-5) {
    LinearModel<Model::kStates, Model::kInputs> result;
    for (int i = 0; i < Model::kStates; ++i) {
        const typename Model::State delta = Model::State::Unit(i) * step;
        result.a.col(i) = (model.derivative(point.state + delta, point.input) -
                           model.derivative(point.state - delta, point.input)) /
                          (2.0 * step);
    }
    for (int i = 0; i < Model::kInputs; ++i) {
        const typename Model::Input delta = Model::Input::Unit(i) * step;
        result.b.col(i) = (model.derivative(point.state, point.input + delta) -
                           model.derivative(point.state, point.input - delta)) /
                          (2.0 * step);
    }
    return result;
}

/// Quadratic cost weights: \f$\sum x^\top Q x + u^\top R u\f$.
template <int NX, int NU>
struct QuadraticCost {
    Matrix<NX, NX> q;  ///< State weight; symmetric positive semidefinite.
    Matrix<NU, NU> r;  ///< Torque weight; symmetric positive definite.
};

/// Gain K of the linear-quadratic regulator `u = -K x` for a Riccati solution P.
template <int NX, int NU>
Matrix<NU, NX> lqrGain(const LinearModel<NX, NU>& model, const QuadraticCost<NX, NU>& cost,
                       const Matrix<NX, NX>& p) {
    const Matrix<NU, NU> s = cost.r + model.b.transpose() * p * model.b;
    return s.inverse() * model.b.transpose() * p * model.a;
}

/**
 * @brief Solves the discrete algebraic Riccati equation by structured doubling.
 *
 * \f$P = A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q\f$.
 * Each iteration doubles the horizon, so convergence takes about ten iterations.
 *
 * @return P, the optimal infinite-horizon cost-to-go matrix.
 * @throws std::runtime_error if it does not converge, for example when (A, B) cannot be stabilised.
 */
template <int NX, int NU>
Matrix<NX, NX> solveDare(const LinearModel<NX, NU>& model, const QuadraticCost<NX, NU>& cost) {
    using Square = Matrix<NX, NX>;
    constexpr int kMaxIterations = 60;
    constexpr double kTolerance = 1e-12;

    Square a = model.a;
    Square g = model.b * cost.r.inverse() * model.b.transpose();
    Square h = cost.q;
    for (int i = 0; i < kMaxIterations; ++i) {
        const Square w = (Square::Identity() + g * h).inverse();
        const Square a_w = a * w;
        const Square h_next = h + a.transpose() * h * w * a;
        const Square g_next = g + a_w * g * a.transpose();
        const Square a_next = a_w * a;
        if (!h_next.allFinite()) {
            break;
        }
        const double change = (h_next - h).norm();
        a = a_next;
        g = 0.5 * (g_next + g_next.transpose());
        h = 0.5 * (h_next + h_next.transpose());
        if (change <= kTolerance * std::max(1.0, h.norm())) {
            // An unstable mode that the input cannot reach can also end the iteration.
            const Square closed_loop = model.a - model.b * lqrGain(model, cost, h);
            if (closed_loop.eigenvalues().cwiseAbs().maxCoeff() < 1.0) {
                return h;
            }
            break;
        }
    }
    throw std::runtime_error("Riccati equation did not converge");
}

}  // namespace pendulum
