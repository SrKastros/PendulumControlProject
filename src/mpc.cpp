#include "pendulum/mpc.hpp"

#include <array>

#include "pendulum/box_qp.hpp"

namespace pendulum {

QuadraticCost<4, 2> trackingCost(const DoublePendulum& model, const TorqueLimits<2>& limits,
                                 double bandwidth) {
    limits.validate();
    // For one joint with inertia J, these weights give the LQR gains J w^2 and 2 J w: a critically
    // damped return at the bandwidth w.
    const Vector<2> inertia = model.massMatrix(kPi / 2.0).diagonal();
    QuadraticCost<4, 2> cost;
    cost.q.setZero();
    cost.r.setZero();
    for (int i = 0; i < 2; ++i) {
        const double torque_weight = 1.0 / (limits.max(i) * limits.max(i));
        const double stiffness = inertia(i) * bandwidth * bandwidth;
        cost.r(i, i) = torque_weight;
        cost.q(i, i) = stiffness * stiffness * torque_weight;
        cost.q(i + 2, i + 2) = 2.0 * stiffness * inertia(i) * torque_weight;
    }
    return cost;
}

MpcLaw::MpcLaw(const DoublePendulum& model, const QuadraticCost<4, 2>& cost)
    : model_(model), cost_(cost) {}

Vector<2> MpcLaw::correction(const TrackingProblem& problem) {
    const LinearModel<4, 2> linear = discretize(
        model_.linearize(problem.reference.state(), problem.feedforward), kPredictionStep);
    const Matrix<4, 4> terminal = solveDare(linear, cost_);

    // Eliminate the states. Going backwards, S_k is the cost-to-go of the free response, and the
    // block of the Hessian for the corrections i <= j is B' S_(j+1) A^(j-i) B, plus R at i = j.
    // Here S_k = A' S_(k+1) A + Q, without the feedback of the Riccati equation.
    std::array<Matrix<4, 4>, kHorizon + 1> to_go;
    to_go[kHorizon] = terminal;
    for (std::size_t k = kHorizon; k-- > 0;) {
        to_go.at(k) = linear.a.transpose() * to_go.at(k + 1) * linear.a + cost_.q;
    }
    Matrix<kVariables, kVariables> hessian;
    Vector<kVariables> gradient;
    Vector<4> free = problem.error;
    for (Eigen::Index j = 0; j < kHorizon; ++j) {
        Matrix<2, 4> carried = linear.b.transpose() * to_go.at(static_cast<std::size_t>(j) + 1);
        hessian.block<2, 2>(2 * j, 2 * j) = carried * linear.b + cost_.r;
        gradient.segment<2>(2 * j) = carried * (linear.a * free);
        for (Eigen::Index i = j - 1; i >= 0; --i) {
            carried = carried * linear.a;
            hessian.block<2, 2>(2 * j, 2 * i) = carried * linear.b;
            hessian.block<2, 2>(2 * i, 2 * j) = hessian.block<2, 2>(2 * j, 2 * i).transpose();
        }
        free = linear.a * free;
    }

    Vector<kVariables> lower;
    Vector<kVariables> upper;
    for (Eigen::Index k = 0; k < kHorizon; ++k) {
        lower.segment<2>(2 * k) = problem.lower;
        upper.segment<2>(2 * k) = problem.upper;
    }
    // The last plan is a good start: it is less than one step old.
    const BoxQpResult<kVariables> result =
        solveBoxQp<kVariables>(hessian, gradient, lower, upper, plan_);
    converged_ = result.converged;
    plan_ = result.solution;
    return plan_.head<2>();
}

}  // namespace pendulum
