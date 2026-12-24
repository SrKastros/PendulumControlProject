#include "pendulum/linear_model.hpp"

#include <gtest/gtest.h>

#include <cmath>

#include "pendulum/integrator.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

TEST(Linearization, MatchesNumericalDerivativesAtRestAndMoving) {
    const DoublePendulum model(test::withoutDryFriction());
    for (int i = 0; i < 50; ++i) {
        const Equilibrium<4, 1> point{3.0 * Vector<4>::Random(), Vector<1>::Random()};
        const auto analytic = model.linearize(point.state, point.input);
        const auto numerical = numericalLinearization(model, point);
        EXPECT_LT((analytic.a - numerical.a).norm(), 1e-6 * (1.0 + analytic.a.norm()));
        EXPECT_LT((analytic.b - numerical.b).norm(), 1e-6 * (1.0 + analytic.b.norm()));
    }
}

TEST(Linearization, UprightHasTwoUnstableModes) {
    const DoublePendulum model(test::frictionless());
    const auto upright = DoublePendulum::upright();
    const auto eigenvalues = model.linearize(upright.state, upright.input).a.eigenvalues();
    EXPECT_EQ((eigenvalues.real().array() > 1e-6).count(), 2);
}

TEST(Linearization, OneMotorControlsBothLinks) {
    const DoublePendulum model(loadRig(PENDULUM_RIG_FILE).pendulum);
    const auto upright = DoublePendulum::upright();
    const auto linear = model.linearize(upright.state, upright.input);
    Matrix<4, 4> reach;
    reach << linear.b, linear.a * linear.b, linear.a * linear.a * linear.b,
        linear.a * linear.a * linear.a * linear.b;
    EXPECT_EQ(reach.fullPivLu().rank(), 4);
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
    const auto upright = DoublePendulum::upright();
    const auto discrete = discretize(model.linearize(upright.state, upright.input), 0.005);
    const Vector<4> offset(1e-4, -2e-4, 1e-4, 2e-4);
    const Vector<1> torque(1e-4);
    Vector<4> state = upright.state + offset;
    for (int i = 0; i < 10; ++i) {
        state = rk4Step(model, state, upright.input + torque, 0.0005);
    }
    const Vector<4> predicted = discrete.a * offset + discrete.b * torque;
    EXPECT_LT((state - upright.state - predicted).norm(), 1e-9);
}

TEST(Riccati, SolutionSatisfiesTheEquationAndStabilises) {
    const DoublePendulum model(test::links());
    const auto upright = DoublePendulum::upright();
    const auto discrete = discretize(model.linearize(upright.state, upright.input), 0.005);
    QuadraticCost<4, 1> cost;
    cost.q = Vector<4>(10.0, 10.0, 0.1, 0.1).asDiagonal();
    cost.r << 1.0;
    const Matrix<4, 4> p = solveDare(discrete, cost);
    const Matrix<1, 4> k = lqrGain(discrete, cost, p);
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
