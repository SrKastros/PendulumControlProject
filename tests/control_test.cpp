#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/simulation.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using test::kDegree;
using test::kPeriod;
using test::offUpright;

using Samples = std::vector<Sample<4, 1>>;

/// Largest error over the last second [rad].
double finalSway(const Samples& samples) {
    const auto last_second = static_cast<std::ptrdiff_t>(1.0 / kPeriod);
    double worst = 0.0;
    for (auto it = samples.end() - last_second; it != samples.end(); ++it) {
        worst = std::max(worst, offUpright(it->state));
    }
    return worst;
}

SimulationOptions<4, 1> simulation(const Rig& rig) {
    SimulationOptions<4, 1> options;
    options.duration = 6.0;
    options.limits = rig.torque_limits;
    options.delay_periods = 1;
    return options;
}

/// Every balancing controller, without the swing-up. The network was trained for the shipped rig.
class Balance : public testing::TestWithParam<const char*> {
  protected:
    Balance() {
        ControllerOptions options;
        options.policy_file = PENDULUM_SHIPPED_POLICY_FILE;
        controller_ = makeController(GetParam(), rig_, options);
    }

    Samples run(const Vector<4>& offset, const DoublePendulumParameters& actual,
                const SimulationOptions<4, 1>& options, const EncoderModel& encoders = {}) {
        EncoderFeedback feedback(*controller_, DoublePendulum(rig_.pendulum), kPeriod, encoders);
        const Vector<4> start = DoublePendulum::upright().state + offset;
        return simulate(DoublePendulum(actual), feedback, start, options);
    }

    const Rig rig_ = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    std::unique_ptr<Controller<4, 1>> controller_;
};

TEST_P(Balance, HoldsBothLinksFromAnySideOfUpright) {
    for (const Vector<2>& degrees :
         {Vector<2>(5.0, 5.0), Vector<2>(-5.0, -5.0), Vector<2>(12.0, 0.0), Vector<2>(0.0, 5.0)}) {
        Vector<4> offset = Vector<4>::Zero();
        offset.head<2>() = degrees * kDegree;
        const auto samples = run(offset, rig_.pendulum, simulation(rig_));
        EXPECT_LT(finalSway(samples), 3.0 * kDegree) << "start " << degrees.transpose();
        for (const auto& sample : samples) {
            ASSERT_LE(std::abs(sample.torque(0)), rig_.torque_limits.max(0));
        }
    }
}

TEST_P(Balance, ToleratesWrongMassesFrictionAndZeros) {
    for (const double factor : {0.8, 1.2}) {
        DoublePendulumParameters actual = rig_.pendulum;
        for (LinkParameters* link : {&actual.upper, &actual.lower}) {
            link->mass *= factor;
            link->com_inertia *= factor;
            link->coulomb_friction *= factor;
            link->viscous_friction *= 2.0;
        }
        EncoderModel encoders;
        encoders.elbow_zero = 0.5 * kDegree;
        const Vector<4> offset(3.0 * kDegree, 3.0 * kDegree, 0.0, 0.0);
        const auto samples = run(offset, actual, simulation(rig_), encoders);
        EXPECT_LT(finalSway(samples), 8.0 * kDegree) << "factor " << factor;
    }
}

TEST_P(Balance, SurvivesAPushOnTheMotor) {
    auto options = simulation(rig_);
    options.disturbance = [](double time) {
        return Vector<1>(time > 2.0 && time < 2.05 ? 0.04 : 0.0);
    };
    EXPECT_LT(finalSway(run(Vector<4>::Zero(), rig_.pendulum, options)), 3.0 * kDegree);
}

INSTANTIATE_TEST_SUITE_P(Controllers, Balance, testing::Values("pid", "mpc", "neural"),
                         [](const auto& instance) { return std::string(instance.param); });

TEST(OpenLoop, FallsWithoutControl) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    PolicyController<4, 1> nothing([](const Vector<4>&) { return Vector<1>::Zero().eval(); },
                                   DoublePendulum::upright(), rig.torque_limits);
    const Vector<4> start = DoublePendulum::upright().state + Vector<4>(0.0, 0.05, 0.0, 0.0);
    const auto samples = simulate(DoublePendulum(rig.pendulum), nothing, start, simulation(rig));
    EXPECT_GT(finalSway(samples), 1.0);
}

TEST(Controllers, RejectAnUnknownName) {
    EXPECT_THROW(makeController("lqr", loadRig(PENDULUM_RIG_FILE), {}), std::invalid_argument);
}

// ---- Parts

QuadraticCost<4, 1> testCost() {
    QuadraticCost<4, 1> cost;
    cost.q = Vector<4>(10.0, 10.0, 0.1, 0.1).asDiagonal();
    cost.r << 30.0;
    return cost;
}

LinearModel<4, 1> uprightModel(const Rig& rig) {
    const auto upright = DoublePendulum::upright();
    return DoublePendulum(rig.pendulum).linearize(upright.state, upright.input);
}

TEST(Pid, DesignMatchesTheRegulatorWithoutAnIntegral) {
    const auto linear = uprightModel(loadRig(PENDULUM_RIG_FILE));
    const auto discrete = discretize(linear, kPeriod);
    const Matrix<1, 4> gain = lqrGain(discrete, testCost(), solveDare(discrete, testCost()));
    const PidGains pid = designPid(linear, testCost(), 1e-6, kPeriod);
    const Vector<4> gains(pid.shoulder_proportional, pid.elbow_proportional,
                          pid.shoulder_derivative, pid.elbow_derivative);
    EXPECT_LT((gains.transpose() - gain).norm(), 0.01 * gain.norm());
}

TEST(Mpc, EqualsLqrAwayFromTheLimits) {
    const auto upright = DoublePendulum::upright();
    const auto discrete = discretize(uprightModel(loadRig(PENDULUM_RIG_FILE)), kPeriod);
    const Matrix<1, 4> gain = lqrGain(discrete, testCost(), solveDare(discrete, testCost()));
    MpcController<4, 1, 50> mpc(discrete, testCost(), upright, {Vector<1>(100.0)});
    const Vector<4> offset(0.02, -0.01, -0.1, 0.05);
    EXPECT_NEAR(mpc.compute(upright.state + offset)(0), -(gain * offset)(0), 1e-7);
}

TEST(Mpc, EstimatesAConstantDisturbance) {
    Rig rig = loadRig(PENDULUM_RIG_FILE);
    rig.pendulum.upper.coulomb_friction = 0.0;
    rig.pendulum.lower.coulomb_friction = 0.0;
    const auto upright = DoublePendulum::upright();
    MpcController<4, 1, 50> mpc(discretize(uprightModel(rig), kPeriod), testCost(), upright,
                                rig.torque_limits);
    SimulationOptions<4, 1> options;
    options.duration = 10.0;
    options.limits = rig.torque_limits;
    options.disturbance = [](double) { return Vector<1>(0.01); };
    simulate(DoublePendulum(rig.pendulum), mpc, upright.state, options);
    EXPECT_NEAR(mpc.disturbance()(0), 0.01, 1e-3);
    EXPECT_TRUE(mpc.converged());
}

TEST(Observer, FindsTheSpeedsFromNoisyEncoders) {
    const DoublePendulum model(loadRig(PENDULUM_RIG_FILE).pendulum);
    StateObserver observer(model, kPeriod);
    std::mt19937 generator(1);
    std::normal_distribution<double> noise(0.0, 0.001);
    Vector<4> state(1.0, 2.0, 0.0, 0.0);
    double sum = 0.0;
    int count = 0;
    for (int k = 0; k < 1500; ++k) {
        const double torque = 0.05 * std::sin(0.01 * k);
        state = rk4Step(model, state, Vector<1>(torque), kPeriod);
        // The observer starts without the speeds, and the elbow is measured from the upper link.
        const double upper = state(0) + noise(generator);
        const Vector<2> angles(upper, upper + state(1) - state(0) + noise(generator));
        if (k == 0) {
            observer.reset(angles);
        }
        const Vector<4> error = observer.update(angles, torque) - state;
        if (k > 100) {
            sum += error.tail<2>().squaredNorm();
            ++count;
        }
    }
    // Differences of the same readings would be wrong by about 0.7 rad/s.
    EXPECT_LT(std::sqrt(sum / count), 0.15);
}

TEST(PolicyController, StopsAfterAnInvalidOutput) {
    bool broken = true;
    const TorqueLimits<1> limits{Vector<1>(0.3)};
    PolicyController<4, 1> policy(
        [&](const Vector<4>&) {
            return Vector<1>(broken ? std::numeric_limits<double>::quiet_NaN() : 1.0);
        },
        {Vector<4>::Zero(), Vector<1>::Zero()}, limits);
    EXPECT_EQ(policy.compute(Vector<4>::Zero())(0), 0.0);
    broken = false;
    EXPECT_TRUE(policy.faulted());
    EXPECT_EQ(policy.compute(Vector<4>::Zero())(0), 0.0);
    policy.reset();
    EXPECT_DOUBLE_EQ(policy.compute(Vector<4>::Zero())(0), 0.3);
}

}  // namespace
}  // namespace pendulum
