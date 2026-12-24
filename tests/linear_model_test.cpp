#include "pendulum/linear_model.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "pendulum/integrator.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using test::doubleLinks;
using test::withoutCoulomb;

template <typename Model, typename Point>
void expectMatchesNumericalDerivatives(const Model& model, const Point& point) {
    const auto analytic = model.linearize(point);
    const auto numerical = numericalLinearization(model, point);
    EXPECT_LT((analytic.a - numerical.a).norm(), 1e-6 * (1.0 + analytic.a.norm()));
    EXPECT_LT((analytic.b - numerical.b).norm(), 1e-6 * (1.0 + analytic.b.norm()));
}

TEST(Linearization, SinglePendulumMatchesNumericalDerivatives) {
    const SinglePendulum model(withoutCoulomb());
    for (const double angle : {0.0, 0.7, kPi / 2.0, kPi}) {
        expectMatchesNumericalDerivatives(model, model.equilibriumAt(angle));
    }
}

TEST(Linearization, DoublePendulumMatchesNumericalDerivatives) {
    const DoublePendulum model(doubleLinks());
    for (const double upper : {0.0, 0.7, kPi}) {
        for (const double lower : {0.0, 2.1, kPi}) {
            expectMatchesNumericalDerivatives(model, model.equilibriumAt(upper, lower));
        }
    }
}

TEST(Linearization, UprightDoublePendulumHasTwoUnstableModes) {
    // The old notes lost the minus sign of the first gravity term, which leaves only one.
    const DoublePendulum model(test::frictionlessDoubleLinks());
    const auto linear = model.linearize(model.equilibriumAt(kPi, kPi));
    const auto eigenvalues = linear.a.eigenvalues();
    EXPECT_EQ((eigenvalues.real().array() > 1e-6).count(), 2);
}

TEST(Discretization, MatchesTheClosedFormOfADoubleIntegrator) {
    LinearModel<2, 1> continuous;
    continuous.a << 0.0, 1.0, 0.0, 0.0;
    continuous.b << 0.0, 1.0;
    const auto discrete = discretize(continuous, 0.1);
    EXPECT_LT((discrete.a - (Matrix<2, 2>() << 1.0, 0.1, 0.0, 1.0).finished()).norm(), 1e-14);
    EXPECT_LT((discrete.b - Vector<2>(0.005, 0.1)).norm(), 1e-14);
}

TEST(Discretization, PredictsTheNonlinearModelNearUpright) {
    const SinglePendulum model(withoutCoulomb());
    const auto upright = model.equilibriumAt(kPi);
    const auto discrete = discretize(model.linearize(upright), 0.005);
    const Vector<2> offset(1e-4, -2e-4);
    const Vector<1> torque(1e-4);
    Vector<2> state = upright.state + offset;
    for (int i = 0; i < 10; ++i) {
        state = rk4Step(model, state, upright.input + torque, 0.0005);
    }
    const Vector<2> predicted = discrete.a * offset + discrete.b * torque;
    EXPECT_LT((state - upright.state - predicted).norm(), 1e-10);
}

TEST(Riccati, SolutionSatisfiesTheEquationAndStabilises) {
    const DoublePendulum model(doubleLinks());
    const auto discrete = discretize(model.linearize(model.equilibriumAt(kPi, kPi)), 0.005);
    QuadraticCost<4, 2> cost;
    cost.q = Vector<4>(10.0, 10.0, 0.1, 0.1).asDiagonal();
    cost.r = Matrix<2, 2>::Identity();
    const Matrix<4, 4> p = solveDare(discrete, cost);
    const Matrix<2, 4> k = lqrGain(discrete, cost, p);
    const Matrix<4, 4> closed = discrete.a - discrete.b * k;
    const Matrix<4, 4> residual = discrete.a.transpose() * p * closed + cost.q - p;
    EXPECT_LT(residual.norm(), 1e-8 * p.norm());
    EXPECT_LT(closed.eigenvalues().cwiseAbs().maxCoeff(), 1.0);
}

TEST(Riccati, RejectsAnUncontrollableUnstableModel) {
    LinearModel<2, 1> model;
    model.a << 1.1, 0.0, 0.0, 0.5;
    model.b << 0.0, 1.0;
    QuadraticCost<2, 1> cost;
    cost.q.setIdentity();
    cost.r.setIdentity();
    EXPECT_THROW(solveDare(model, cost), std::runtime_error);
}

}  // namespace
}  // namespace pendulum
