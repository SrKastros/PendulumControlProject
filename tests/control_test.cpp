#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "pendulum/mpc.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/simulation.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

constexpr double kPeriod = 0.002;
constexpr double kDegree = kPi / 180.0;

const TorqueLimits<1> kStrongMotor{Vector<1>(0.30)};  // Can lift the link from any angle.
const TorqueLimits<1> kWeakMotor{Vector<1>(0.15)};    // Loses to gravity beyond about 35 degrees.

using SingleController = std::unique_ptr<Controller<2, 1>>;
using MakeController = std::function<SingleController(
    const SinglePendulum&, const Equilibrium<2, 1>&, const TorqueLimits<1>&)>;

SingleController makePid(const SinglePendulum& model, const Equilibrium<2, 1>& target,
                         const TorqueLimits<1>& limits) {
    const PidGains gains = designPid(model.linearize(target), {12.0, 0.9, 2.0});
    return std::make_unique<PidController>(gains, target, limits, kPeriod);
}

QuadraticCost<2, 1> singleCost() {
    QuadraticCost<2, 1> cost;
    cost.q = Vector<2>(10.0, 0.1).asDiagonal();
    cost.r << 1.0;
    return cost;
}

SingleController makeMpc(const SinglePendulum& model, const Equilibrium<2, 1>& target,
                         const TorqueLimits<1>& limits) {
    return std::make_unique<MpcController<2, 1, 50>>(discretize(model.linearize(target), kPeriod),
                                                     singleCost(), target, limits);
}

/// Largest angle error over the last second [rad].
double finalError(const std::vector<Sample<2, 1>>& samples, double target) {
    const auto last_second = static_cast<std::ptrdiff_t>(1.0 / kPeriod);
    double worst = 0.0;
    for (auto it = samples.end() - last_second; it != samples.end(); ++it) {
        worst = std::max(worst, std::abs(wrapAngle(it->state(0) - target)));
    }
    return worst;
}

struct ControllerCase {
    std::string name;
    MakeController make;
};

class SingleControl : public testing::TestWithParam<ControllerCase> {
  protected:
    SimulationOptions<2, 1> options(const TorqueLimits<1>& limits) const {
        SimulationOptions<2, 1> result;
        result.duration = 8.0;
        result.period = kPeriod;
        result.limits = limits;
        return result;
    }

    const SinglePendulum rig_{test::rigParameters()};
    const Equilibrium<2, 1> upright_ = rig_.equilibriumAt(kPi);
};

TEST(OpenLoop, UprightPendulumFallsWithoutControl) {
    const SinglePendulum model(test::rigParameters());
    PolicyController<2, 1> nothing([](const Vector<2>&) { return Vector<1>::Zero().eval(); },
                                   model.equilibriumAt(kPi), kStrongMotor);
    SimulationOptions<2, 1> options;
    options.limits = kStrongMotor;
    const auto samples = simulate(model, nothing, {kPi + 5.0 * kDegree, 0.0}, options);
    const double largest =
        std::abs(std::max_element(samples.begin(), samples.end(),
                                  [](const auto& a, const auto& b) {
                                      return std::abs(wrapAngle(a.state(0) - kPi)) <
                                             std::abs(wrapAngle(b.state(0) - kPi));
                                  })
                     ->state(0) -
                 kPi);
    EXPECT_GT(largest, 90.0 * kDegree);
}

TEST_P(SingleControl, StabilisesUprightFromBothSides) {
    const auto controller = GetParam().make(rig_, upright_, kStrongMotor);
    for (const double start : {-40.0, -5.0, 5.0, 40.0}) {
        const auto samples =
            simulate(rig_, *controller, {kPi + start * kDegree, 0.0}, options(kStrongMotor));
        EXPECT_LT(finalError(samples, kPi), 0.5 * kDegree) << "start " << start;
    }
}

TEST_P(SingleControl, LiftsTheLinkFromHangingWithAStrongMotor) {
    const auto controller = GetParam().make(rig_, upright_, kStrongMotor);
    const auto samples = simulate(rig_, *controller, {0.05, 0.0}, options(kStrongMotor));
    EXPECT_LT(finalError(samples, kPi), 0.5 * kDegree);
}

TEST_P(SingleControl, StabilisesWithAWeakMotorInsideItsReach) {
    const auto controller = GetParam().make(rig_, upright_, kWeakMotor);
    const auto samples =
        simulate(rig_, *controller, {kPi + 20.0 * kDegree, 0.0}, options(kWeakMotor));
    EXPECT_LT(finalError(samples, kPi), 0.5 * kDegree);
    for (const auto& sample : samples) {
        ASSERT_LE(std::abs(sample.torque(0)), kWeakMotor.max(0));
    }
}

TEST_P(SingleControl, HoldsAnAngleAgainstGravity) {
    const auto target = rig_.equilibriumAt(kPi / 2.0);
    const auto controller = GetParam().make(rig_, target, kStrongMotor);
    const auto samples = simulate(rig_, *controller, {kPi / 2.0 + 0.3, 0.0}, options(kStrongMotor));
    EXPECT_LT(finalError(samples, kPi / 2.0), 0.5 * kDegree);
}

TEST_P(SingleControl, RemovesTheErrorOfAConstantDisturbance) {
    const auto controller = GetParam().make(rig_, upright_, kStrongMotor);
    auto setup = options(kStrongMotor);
    setup.disturbance = [](double) { return Vector<1>(0.05); };
    const auto samples = simulate(rig_, *controller, {kPi, 0.0}, setup);
    EXPECT_LT(finalError(samples, kPi), 0.5 * kDegree);
}

TEST_P(SingleControl, ToleratesModelErrorDelayAndEncoderResolution) {
    // The controller believes the nominal rig; the simulated one is heavier with more friction.
    SinglePendulumParameters actual = test::rigParameters();
    actual.mass *= 1.2;
    actual.com_inertia *= 1.2;
    actual.viscous_friction *= 2.0;
    actual.coulomb_friction *= 1.5;
    const auto controller = GetParam().make(rig_, upright_, kStrongMotor);

    auto setup = options(kStrongMotor);
    setup.delay_periods = 1;
    const double start = kPi + 15.0 * kDegree;
    // A 14-bit encoder, with the rate from a tracking loop of 100 rad/s bandwidth.
    setup.sensor = [angle = start, rate = 0.0](const Vector<2>& state) mutable {
        constexpr double kCount = 2.0 * kPi / 16384.0;
        constexpr double kBandwidth = 100.0;
        const double measured = std::round(state(0) / kCount) * kCount;
        angle += kPeriod * rate;
        const double error = measured - angle;
        angle += kPeriod * 2.0 * kBandwidth * error;
        rate += kPeriod * kBandwidth * kBandwidth * error;
        return Vector<2>(measured, rate);
    };
    const auto samples = simulate(SinglePendulum(actual), *controller, {start, 0.0}, setup);
    EXPECT_LT(finalError(samples, kPi), 1.0 * kDegree);
}

INSTANTIATE_TEST_SUITE_P(Controllers, SingleControl,
                         testing::Values(ControllerCase{"Pid", makePid},
                                         ControllerCase{"Mpc", makeMpc}),
                         [](const auto& instance) { return instance.param.name; });

TEST(Pid, DesignPlacesThePoles) {
    const SinglePendulum model(test::withoutCoulomb());
    const auto linear = model.linearize(model.equilibriumAt(kPi));
    const PidGains gains = designPid(linear, {12.0, 0.9, 2.0});
    // States: angle error, rate and the integral of the angle error.
    Matrix<3, 3> closed = Matrix<3, 3>::Zero();
    closed.topLeftCorner<2, 2>() =
        linear.a - linear.b * Eigen::RowVector2d(gains.proportional, gains.derivative);
    closed.block<2, 1>(0, 2) = -linear.b * gains.integral;
    closed(2, 0) = 1.0;
    // Characteristic polynomial of the requested poles: (s^2 + 21.6 s + 144)(s + 2).
    for (const std::complex<double> s : closed.eigenvalues()) {
        EXPECT_LT(std::abs((s * s + 21.6 * s + 144.0) * (s + 2.0)), 1e-8);
    }
}

TEST(Mpc, EqualsLqrAwayFromTheLimits) {
    const SinglePendulum model(test::withoutCoulomb());
    const auto upright = model.equilibriumAt(kPi);
    const auto discrete = discretize(model.linearize(upright), kPeriod);
    const auto cost = singleCost();
    const Matrix<1, 2> gain = lqrGain(discrete, cost, solveDare(discrete, cost));
    MpcController<2, 1, 50> mpc(discrete, cost, upright, {Vector<1>(100.0)});
    const Vector<2> offset(0.02, -0.1);
    EXPECT_NEAR(mpc.compute(upright.state + offset)(0), upright.input(0) - (gain * offset)(0),
                1e-7);
}

TEST(Mpc, EstimatesAConstantDisturbance) {
    const SinglePendulum model(test::withoutCoulomb());
    const auto upright = model.equilibriumAt(kPi);
    MpcController<2, 1, 50> mpc(discretize(model.linearize(upright), kPeriod), singleCost(),
                                upright, kStrongMotor);
    SimulationOptions<2, 1> options;
    options.limits = kStrongMotor;
    options.disturbance = [](double) { return Vector<1>(0.05); };
    const auto samples = simulate(model, mpc, upright.state, options);
    EXPECT_NEAR(mpc.disturbance()(0), 0.05, 1e-4);
    EXPECT_NEAR(samples.back().state(0), kPi, 1e-4);
    EXPECT_TRUE(mpc.converged());
}

TEST(Mpc, StabilisesTheUprightDoublePendulum) {
    const DoublePendulum model(test::doubleLinks());
    const auto upright = model.equilibriumAt(kPi, kPi);
    QuadraticCost<4, 2> cost;
    cost.q = Vector<4>(10.0, 10.0, 0.1, 0.1).asDiagonal();
    cost.r.setIdentity();
    const TorqueLimits<2> limits{Vector<2>(1.0, 0.5)};
    MpcController<4, 2, 20> mpc(discretize(model.linearize(upright), kPeriod), cost, upright,
                                limits);
    SimulationOptions<4, 2> options;
    options.limits = limits;
    const Vector<4> offset(0.15, -0.1, 0.0, 0.0);
    const auto samples = simulate(model, mpc, upright.state + offset, options);
    EXPECT_LT((samples.back().state - upright.state).norm(), 1e-3);
}

TEST(PolicyController, RunsAPolicyWithinTheLimits) {
    const SinglePendulum model(test::rigParameters());
    const auto upright = model.equilibriumAt(kPi);
    PolicyController<2, 1> policy(
        [](const Vector<2>& error) { return Vector<1>(-2.0 * error(0) - 0.2 * error(1)); }, upright,
        kStrongMotor);
    SimulationOptions<2, 1> options;
    options.limits = kStrongMotor;
    const auto samples = simulate(model, policy, {kPi + 0.3, 0.0}, options);
    EXPECT_NEAR(samples.back().state(0), kPi, 1.0 * kDegree);
    EXPECT_DOUBLE_EQ(policy.compute({kPi - 1.0, 0.0})(0), 0.30);
}

TEST(PolicyController, StopsAfterAnInvalidOutput) {
    bool broken = true;
    PolicyController<2, 1> policy(
        [&](const Vector<2>&) {
            return Vector<1>(broken ? std::numeric_limits<double>::quiet_NaN() : 0.1);
        },
        {Vector<2>::Zero(), Vector<1>::Zero()}, kStrongMotor);
    EXPECT_EQ(policy.compute(Vector<2>::Zero())(0), 0.0);
    broken = false;
    EXPECT_TRUE(policy.faulted());
    EXPECT_EQ(policy.compute(Vector<2>::Zero())(0), 0.0);
    policy.reset();
    EXPECT_DOUBLE_EQ(policy.compute(Vector<2>::Zero())(0), 0.1);
}

}  // namespace
}  // namespace pendulum
