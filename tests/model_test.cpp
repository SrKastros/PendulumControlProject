#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "pendulum/integrator.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using test::doubleLinks;
using test::frictionless;
using test::frictionlessDoubleLinks;
using test::rigParameters;

constexpr double kStep = 0.0005;  // The simulator's default integration step.

/// Largest energy change during a free swing, relative to the starting energy.
template <typename Model>
double energyDrift(const Model& model, typename Model::State state, double duration) {
    const double start = model.energy(state);
    double drift = 0.0;
    for (int i = 0; i < static_cast<int>(duration / kStep); ++i) {
        state = rk4Step(model, state, Model::Input::Zero(), kStep);
        drift = std::max(drift, std::abs(model.energy(state) - start));
    }
    return drift / start;
}

TEST(SinglePendulum, ConservesEnergyWithoutFriction) {
    // The old Python simulator gained enough energy from this start to go over the top.
    EXPECT_LT(energyDrift(SinglePendulum(frictionless()), {3.0, 0.0}, 60.0), 1e-8);
}

TEST(DoublePendulum, ConservesEnergyWithoutFriction) {
    EXPECT_LT(energyDrift(DoublePendulum(frictionlessDoubleLinks()), {2.0, 2.6, 0.0, 0.0}, 60.0),
              1e-6);
}

TEST(SinglePendulum, SmallSwingHasTheAnalyticPeriod) {
    const SinglePendulum model(frictionless());
    const double period = 2.0 * kPi * std::sqrt(model.inertia() / model.gravityTorque());
    const int steps = 10000;
    SinglePendulum::State state(1e-4, 0.0);
    for (int i = 0; i < steps; ++i) {
        state = rk4Step(model, state, SinglePendulum::Input::Zero(), period / steps);
    }
    EXPECT_NEAR(state(0), 1e-4, 1e-11);
    EXPECT_NEAR(state(1), 0.0, 1e-9);
}

TEST(Integrator, ErrorFallsWithTheFourthPowerOfTheStep) {
    const SinglePendulum model(frictionless());
    const auto run = [&](int steps) {
        SinglePendulum::State state(2.0, 0.0);
        for (int i = 0; i < steps; ++i) {
            state = rk4Step(model, state, SinglePendulum::Input::Zero(), 1.0 / steps);
        }
        return state;
    };
    const SinglePendulum::State exact = run(20000);
    const double ratio = (run(400) - exact).norm() / (run(800) - exact).norm();
    EXPECT_NEAR(std::log2(ratio), 4.0, 0.2);
}

/// Energy must change exactly as fast as the motors and friction exchange it.
template <typename Model>
void expectPowerBalance(const Model& model) {
    for (int i = 0; i < 100; ++i) {
        const typename Model::State state = 3.0 * Model::State::Random();
        const typename Model::Input torque = Model::Input::Random();
        const typename Model::State rate = model.derivative(state, torque);
        const double h = 1e-6;
        const double change =
            (model.energy(state + h * rate) - model.energy(state - h * rate)) / (2.0 * h);
        EXPECT_NEAR(change, model.power(state, torque), 1e-6 * (1.0 + std::abs(change)));
    }
}

TEST(SinglePendulum, EnergyMatchesMotorAndFrictionPower) {
    expectPowerBalance(SinglePendulum(rigParameters()));
}

TEST(DoublePendulum, EnergyMatchesMotorAndFrictionPower) {
    expectPowerBalance(DoublePendulum(doubleLinks()));
}

TEST(SinglePendulum, FrictionOnlyRemovesEnergy) {
    const SinglePendulum model(rigParameters());
    for (const double rate : {-5.0, -0.01, 0.01, 5.0}) {
        EXPECT_LT(model.power({0.3, rate}, SinglePendulum::Input::Zero()), 0.0);
    }
}

/// Lagrangian built from the Cartesian motion of each centre of mass, not from the library.
double lagrangian(const DoublePendulumParameters& p, const Vector<2>& q, const Vector<2>& w) {
    const Vector<2> joint_velocity =
        p.upper_length * w(0) * Vector<2>(std::cos(q(0)), std::sin(q(0)));
    const Vector<2> v1 = p.upper.com_distance * w(0) * Vector<2>(std::cos(q(0)), std::sin(q(0)));
    const Vector<2> v2 =
        joint_velocity + p.lower.com_distance * w(1) * Vector<2>(std::cos(q(1)), std::sin(q(1)));
    const double y1 = -p.upper.com_distance * std::cos(q(0));
    const double y2 = -p.upper_length * std::cos(q(0)) - p.lower.com_distance * std::cos(q(1));
    return 0.5 * p.upper.mass * v1.squaredNorm() + 0.5 * p.lower.mass * v2.squaredNorm() +
           0.5 * p.upper.com_inertia * w(0) * w(0) + 0.5 * p.lower.com_inertia * w(1) * w(1) -
           p.gravity * (p.upper.mass * y1 + p.lower.mass * y2);
}

TEST(DoublePendulum, SatisfiesTheEulerLagrangeEquations) {
    const DoublePendulumParameters p = doubleLinks();
    const DoublePendulum model(p);
    const double h = 1e-4;
    for (int trial = 0; trial < 50; ++trial) {
        const DoublePendulum::State state = 3.0 * DoublePendulum::State::Random();
        const DoublePendulum::Input torque = DoublePendulum::Input::Random();
        const Vector<2> q = state.head<2>();
        const Vector<2> w = state.tail<2>();
        const Vector<2> acceleration = model.derivative(state, torque).tail<2>();

        const auto momentum = [&](const Vector<2>& angle, const Vector<2>& rate) {
            Vector<2> result;
            for (int i = 0; i < 2; ++i) {
                const Vector<2> d = h * Vector<2>::Unit(i);
                result(i) =
                    (lagrangian(p, angle, rate + d) - lagrangian(p, angle, rate - d)) / (2 * h);
            }
            return result;
        };
        const Vector<2> momentum_rate = (momentum(q + h * w, w + h * acceleration) -
                                         momentum(q - h * w, w - h * acceleration)) /
                                        (2 * h);
        Vector<2> slope;
        for (int i = 0; i < 2; ++i) {
            const Vector<2> d = h * Vector<2>::Unit(i);
            slope(i) = (lagrangian(p, q + d, w) - lagrangian(p, q - d, w)) / (2 * h);
        }
        // Joint 2 acts between the links, so it pushes them in opposite directions.
        const double joint1 = torque(0) - p.upper.viscous_friction * w(0);
        const double joint2 = torque(1) - p.lower.viscous_friction * (w(1) - w(0));
        const Vector<2> force(joint1 - joint2, joint2);
        EXPECT_LT((momentum_rate - slope - force).norm(), 1e-5);
    }
}

TEST(SinglePendulum, EquilibriumTorqueHoldsAnyAngle) {
    const SinglePendulum model(rigParameters());
    for (const double angle : {0.0, 0.7, kPi / 2.0, kPi}) {
        const auto point = model.equilibriumAt(angle);
        EXPECT_LT(model.derivative(point.state, point.input).norm(), 1e-12);
    }
}

TEST(DoublePendulum, EquilibriumTorquesHoldAnyAngles) {
    const DoublePendulum model(doubleLinks());
    const auto point = model.equilibriumAt(0.7, 2.1);
    EXPECT_LT(model.derivative(point.state, point.input).norm(), 1e-12);
}

TEST(Parameters, RejectsUnphysicalValues) {
    SinglePendulumParameters single = rigParameters();
    single.mass = 0.0;
    EXPECT_THROW(SinglePendulum{single}, std::invalid_argument);
    single.mass = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(SinglePendulum{single}, std::invalid_argument);

    DoublePendulumParameters links = doubleLinks();
    links.lower.viscous_friction = -1.0;
    EXPECT_THROW(DoublePendulum{links}, std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
