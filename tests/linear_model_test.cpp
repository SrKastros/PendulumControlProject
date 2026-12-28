#include "pendulum/linear_model.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "pendulum/integrator.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

const Vector<4> kUpright(kPi, kPi, 0.0, 0.0);

TEST(Linearization, MatchesNumericalDerivativesAtRestAndMoving) {
    const DoublePendulum model(test::withoutDryFriction());
    for (int i = 0; i < 50; ++i) {
        const Equilibrium<4, 2> point{3.0 * Vector<4>::Random(), Vector<2>::Random()};
        const auto analytic = model.linearize(point.state, point.input);
        const auto numerical = numericalLinearization(model, point);
        EXPECT_LT((analytic.a - numerical.a).norm(), 1e-6 * (1.0 + analytic.a.norm()));
        EXPECT_LT((analytic.b - numerical.b).norm(), 1e-6 * (1.0 + analytic.b.norm()));
    }
}

TEST(Linearization, UprightHasTwoUnstableModes) {
    const DoublePendulum model(test::frictionless());
    const auto eigenvalues = model.linearize(kUpright, Vector<2>::Zero()).a.eigenvalues();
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
    const DoublePendulum model(test::withoutDryFriction());
    const auto discrete = discretize(model.linearize(kUpright, Vector<2>::Zero()), 0.005);
    const Vector<4> offset(1e-4, -2e-4, 1e-4, 2e-4);
    const Vector<2> torque(1e-4, -5e-5);
    Vector<4> state = kUpright + offset;
    for (int i = 0; i < 10; ++i) {
        state = rk4Step(model, state, torque, 0.0005);
    }
    const Vector<4> predicted = discrete.a * offset + discrete.b * torque;
    EXPECT_LT((state - kUpright - predicted).norm(), 1e-9);
}

TEST(Riccati, SolutionSatisfiesTheEquationAndStabilises) {
    const DoublePendulum model(test::links());
    const auto discrete = discretize(model.linearize(kUpright, Vector<2>::Zero()), 0.005);
    QuadraticCost<4, 2> cost;
    cost.q = Vector<4>(10.0, 10.0, 0.1, 0.1).asDiagonal();
    cost.r.setIdentity();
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
