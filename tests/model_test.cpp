#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "pendulum/integrator.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using Input = DoublePendulum::Input;
using State = DoublePendulum::State;

TEST(DoublePendulum, ConservesEnergyWithoutFriction) {
    constexpr double kStep = 0.0005;  // The simulator's default integration step.
    const DoublePendulum model(test::frictionless());
    State state(2.0, 2.6, 0.0, 0.0);
    const double start = model.energy(state);
    double drift = 0.0;
    for (int i = 0; i < static_cast<int>(60.0 / kStep); ++i) {
        state = rk4Step(model, state, Input::Zero(), kStep);
        drift = std::max(drift, std::abs(model.energy(state) - start));
    }
    EXPECT_LT(drift / start, 1e-6);
}

TEST(Integrator, ErrorFallsWithTheFourthPowerOfTheStep) {
    const DoublePendulum model(test::frictionless());
    const auto run = [&](int steps) {
        State state(2.0, 1.0, 0.0, 0.0);
        for (int i = 0; i < steps; ++i) {
            state = rk4Step(model, state, Input::Zero(), 0.5 / steps);
        }
        return state;
    };
    const State exact = run(20000);
    const double ratio = (run(400) - exact).norm() / (run(800) - exact).norm();
    EXPECT_NEAR(std::log2(ratio), 4.0, 0.2);
}

TEST(DoublePendulum, EnergyMatchesMotorAndFrictionPower) {
    const DoublePendulum model(test::links());
    for (int i = 0; i < 100; ++i) {
        const State state = 3.0 * State::Random();
        const Input torque = Input::Random();
        const State rate = model.derivative(state, torque);
        const double h = 1e-6;
        const double change =
            (model.energy(state + h * rate) - model.energy(state - h * rate)) / (2.0 * h);
        EXPECT_NEAR(change, model.power(state, torque), 1e-6 * (1.0 + std::abs(change)));
    }
}

TEST(DoublePendulum, FrictionOnlyRemovesEnergy) {
    const DoublePendulum model(test::links());
    for (int i = 0; i < 100; ++i) {
        EXPECT_LT(model.power(5.0 * State::Random(), Input::Zero()), 0.0);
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
           0.5 * (p.upper.com_inertia + p.upper.drive_inertia) * w(0) * w(0) +
           0.5 * (p.lower.com_inertia + p.lower.drive_inertia) * w(1) * w(1) -
           p.gravity * (p.upper.mass * y1 + p.lower.mass * y2);
}

TEST(DoublePendulum, SatisfiesTheEulerLagrangeEquations) {
    const DoublePendulumParameters p = test::withoutDryFriction();
    const DoublePendulum model(p);
    const double h = 1e-4;
    for (int trial = 0; trial < 50; ++trial) {
        const State state = 3.0 * State::Random();
        const Input torque = Input::Random();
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
        // Each drive stands on the base and turns the absolute angle of its own link.
        const Vector<2> force(torque(0) - p.upper.viscous_friction * w(0),
                              torque(1) - p.lower.viscous_friction * w(1));
        EXPECT_LT((momentum_rate - slope - force).norm(), 1e-5);
    }
}

TEST(DoublePendulum, InverseUndoesTheForwardDynamics) {
    const DoublePendulum model(test::links());
    for (int trial = 0; trial < 50; ++trial) {
        const Reference motion{3.0 * Vector<2>::Random(), 3.0 * Vector<2>::Random(),
                               20.0 * Vector<2>::Random()};
        const Vector<2> acceleration =
            model.derivative(motion.state(), model.inverse(motion)).tail<2>();
        EXPECT_LT((acceleration - motion.acceleration).norm(), 1e-9);
    }
}

TEST(DoublePendulum, HangsWithoutTorque) {
    const DoublePendulum model(test::links());
    EXPECT_EQ(model.derivative(State::Zero(), Input::Zero()).norm(), 0.0);
}

TEST(Parameters, RejectsUnphysicalValues) {
    DoublePendulumParameters links = test::links();
    links.lower.viscous_friction = -1.0;
    EXPECT_THROW(DoublePendulum{links}, std::invalid_argument);
    links = test::links();
    links.upper.mass = 0.0;
    EXPECT_THROW(DoublePendulum{links}, std::invalid_argument);
    links.upper.mass = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(DoublePendulum{links}, std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
