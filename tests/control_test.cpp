#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/integrator.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/simulation.hpp"
#include "pendulum/tour.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using test::kDegree;
using test::kPeriod;
using Samples = std::vector<Sample>;

/// Largest distance from the reference between two times, for each link [rad].
Vector<2> error(const Samples& samples, double from, double to = 1e9) {
    Vector<2> worst = Vector<2>::Zero();
    for (const Sample& s : samples) {
        if (s.time >= from && s.time <= to) {
            worst = worst.cwiseMax((s.state.head<2>() - s.reference.angle).cwiseAbs());
        }
    }
    return worst;
}

SimulationOptions simulation(const Rig& rig) {
    SimulationOptions options;
    options.duration = kTourLength;
    options.limits = rig.torque_limits;
    options.delay_periods = 1;
    options.script = [](double time, ReferenceGenerator& generator) {
        followTour(time, kPeriod, generator);
    };
    return options;
}

/// Every controller, with encoder noise. The network was trained for the shipped rig.
class Follow : public testing::TestWithParam<const char*> {
  protected:
    Follow() {
        ControllerOptions options;
        options.policy_file = PENDULUM_SHIPPED_POLICY_FILE;
        controller_ = makeController(GetParam(), rig_, options);
    }

    Samples run(const DoublePendulumParameters& actual, const SimulationOptions& options,
                const EncoderModel& encoders = {}) {
        EncoderFeedback feedback(*controller_, DoublePendulum(rig_.pendulum), kPeriod, encoders);
        return simulate(DoublePendulum(actual), feedback, Vector<4>::Zero(), options);
    }

    const Rig rig_ = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    std::unique_ptr<Controller> controller_;
};

TEST_P(Follow, KeepsBothLinksOnTheTourWithinTheTorqueLimits) {
    const Samples samples = run(rig_.pendulum, simulation(rig_));
    // The drive receives its angles one period late, which is 1.4 degrees at full speed.
    const double allowed = controller_->mode() == ControlMode::Position ? 1.5 : 1.0;
    EXPECT_LT(error(samples, 0.0).maxCoeff(), allowed * kDegree);
    EXPECT_LT(error(samples, kTourLength - 0.5).maxCoeff(), 0.2 * kDegree);
    double turns = 0.0;
    for (const Sample& s : samples) {
        ASSERT_TRUE((s.torque.cwiseAbs().array() <= rig_.torque_limits.max.array()).all());
        ASSERT_LT(s.state.tail<2>().cwiseAbs().maxCoeff(), rig_.velocity_limit);
        turns = std::max(turns, std::abs(s.state(0)) / (2.0 * kPi));
    }
    EXPECT_GT(turns, 2.5);  // The tour has to include endless rotation.
}

TEST_P(Follow, ToleratesWrongMassesFrictionAndZeros) {
    for (const double factor : {0.8, 1.2}) {
        DoublePendulumParameters actual = rig_.pendulum;
        for (LinkParameters* link : {&actual.upper, &actual.lower}) {
            link->mass *= factor;
            link->com_inertia *= factor;
            link->coulomb_friction *= factor < 1.0 ? 0.0 : 2.0;
            link->viscous_friction *= 3.0;
        }
        EncoderModel encoders;
        encoders.zero_error = Vector<2>(1.0 * kDegree, -1.0 * kDegree);
        const Samples samples = run(actual, simulation(rig_), encoders);
        EXPECT_LT(error(samples, 0.0).maxCoeff(), 7.0 * kDegree) << "factor " << factor;
    }
}

TEST_P(Follow, HoldsAPoseAgainstAConstantLoadAndAPush) {
    SimulationOptions options = simulation(rig_);
    options.duration = 6.0;
    options.script = [](double time, ReferenceGenerator& generator) {
        if (time == 0.0) {
            generator.moveTo(0, kPi);
            generator.moveTo(1, kPi / 2.0);
        }
    };
    options.disturbance = [](double time) {
        const double push = time > 5.0 && time < 5.05 ? 0.1 : 0.0;
        return Vector<2>(time > 2.0 ? 0.08 : 0.0, (time > 2.0 ? -0.05 : 0.0) + push);
    };
    const Samples samples = run(rig_.pendulum, options);
    EXPECT_LT(error(samples, 4.0, 5.0).maxCoeff(), 1.0 * kDegree);
    EXPECT_LT(error(samples, 5.0).maxCoeff(), 15.0 * kDegree);
    EXPECT_LT(error(samples, 5.8).maxCoeff(), 1.5 * kDegree);
}

INSTANTIATE_TEST_SUITE_P(Controllers, Follow, testing::Values("pid", "mpc", "neural", "cascade"),
                         [](const auto& instance) { return std::string(instance.param); });

TEST(Controllers, RejectAnUnknownName) {
    EXPECT_THROW(makeController("lqr", loadRig(PENDULUM_RIG_FILE), {}), std::invalid_argument);
}

// ---- Parts

TEST(ReferenceGenerator, StaysWithinItsLimitsAndArrives) {
    const MotionLimits limits{6.0, 20.0};
    ReferenceGenerator generator(kPeriod, limits);
    generator.moveTo(0, kPi);
    generator.moveTo(1, -0.3);
    Reference before = generator.reference();
    int steps = 0;
    for (; !generator.resting() && steps < 1000; ++steps) {
        const Reference& now = generator.step();
        EXPECT_LE(now.rate.cwiseAbs().maxCoeff(), limits.speed + 1e-9);
        EXPECT_LE((now.rate - before.rate).cwiseAbs().maxCoeff(),
                  1.01 * limits.acceleration * kPeriod);
        before = now;
    }
    // Half a turn takes 0.3 s to speed up, 0.3 s to slow down and the rest at full speed.
    EXPECT_NEAR(steps * kPeriod, kPi / 6.0 + 0.3, 0.1);
    EXPECT_NEAR(std::abs(before.angle(0)), kPi, 1e-6);
    EXPECT_NEAR(before.angle(1), -0.3, 1e-6);
}

TEST(ReferenceGenerator, TakesTheShorterWayAndCountsTurns) {
    ReferenceGenerator generator(kPeriod);
    generator.reset(Vector<4>(4.0 * kPi + 0.2, -0.5, 0.0, 0.0));
    generator.moveTo(0, 0.0);
    generator.moveTo(1, 2.0 * kPi - 1.0);
    for (int i = 0; i < 500; ++i) {
        generator.step();
    }
    EXPECT_NEAR(generator.reference().angle(0), 4.0 * kPi, 1e-6);
    EXPECT_NEAR(generator.reference().angle(1), -1.0, 1e-6);
}

TEST(ReferenceGenerator, SpinsWithoutEndAtALimitedSpeed) {
    ReferenceGenerator generator(kPeriod, {6.0, 20.0});
    generator.spin(0, 100.0);
    for (int i = 0; i < 5000; ++i) {
        generator.step();
    }
    EXPECT_DOUBLE_EQ(generator.reference().rate(0), 6.0);
    EXPECT_GT(generator.reference().angle(0), 18.0 * 2.0 * kPi);
    EXPECT_FALSE(generator.resting());
    generator.spin(0, 0.0);
    for (int i = 0; i < 200; ++i) {
        generator.step();
    }
    EXPECT_EQ(generator.reference().rate(0), 0.0);
}

TEST(Pid, PutsAllThreePolesAtTheBandwidth) {
    DoublePendulumParameters links = test::frictionless();
    links.gravity = 1e-9;  // Leaves only the masses, which the law takes out.
    const DoublePendulum model(links);
    constexpr double kBandwidth = 20.0;
    PidLaw law(model, kBandwidth, 1e-5);
    TrackingProblem problem{};
    problem.lower.setConstant(-1e9);
    problem.upper.setConstant(1e9);
    // The response must satisfy e''' + 3 b e'' + 3 b^2 e' + b^3 e = 0 for the bandwidth b.
    Vector<4> state(1e-4, 0.0, 0.0, 0.0);
    std::vector<double> angle;
    for (int i = 0; i < 20000; ++i) {
        problem.error = state;
        state = rk4Step(model, state, law.correction(problem), 1e-5);
        angle.push_back(state(0));
    }
    const auto at = [&](int i) { return angle.at(static_cast<std::size_t>(i)); };
    constexpr int kGap = 200;
    constexpr double kStep = kGap * 1e-5;
    for (int i = 2000; i < 16000; i += 2000) {
        const double e = at(i);
        const double d1 = (at(i + kGap) - at(i - kGap)) / (2.0 * kStep);
        const double d2 = (at(i + kGap) - 2.0 * e + at(i - kGap)) / (kStep * kStep);
        const double d3 =
            (at(i + 2 * kGap) - 2.0 * at(i + kGap) + 2.0 * at(i - kGap) - at(i - 2 * kGap)) /
            (2.0 * kStep * kStep * kStep);
        const double b = kBandwidth;
        EXPECT_NEAR(d3 + 3 * b * d2 + 3 * b * b * d1 + b * b * b * e, 0.0, 0.01 * b * b * b * 1e-4);
    }
}

TEST(Mpc, EqualsLqrAwayFromTheLimits) {
    const DoublePendulum model(test::withoutDryFriction());
    const TorqueLimits<2> limits{Vector<2>(100.0, 100.0)};
    const auto cost = trackingCost(model, limits, 25.0);
    MpcLaw mpc(model, cost);
    TrackingProblem problem{};
    problem.reference.angle = Vector<2>(kPi, 0.8);
    problem.feedforward = model.inverse(problem.reference);
    problem.lower.setConstant(-100.0);
    problem.upper.setConstant(100.0);
    problem.error = Vector<4>(0.02, -0.01, -0.1, 0.05);
    const auto discrete = discretize(
        model.linearize(problem.reference.state(), problem.feedforward), MpcLaw::kPredictionStep);
    const Matrix<2, 4> gain = lqrGain(discrete, cost, solveDare(discrete, cost));
    const Vector<2> expected = -gain * problem.error;
    EXPECT_LT((mpc.correction(problem) - expected).norm(), 1e-6 * expected.norm());
    EXPECT_TRUE(mpc.converged());
}

TEST(Mpc, RespectsUnequalLimits) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const DoublePendulum model(rig.pendulum);
    MpcLaw mpc(model, trackingCost(model, rig.torque_limits, 25.0));
    TrackingProblem problem{};
    problem.lower = Vector<2>(-0.05, -0.4);
    problem.upper = Vector<2>(0.35, 0.4);
    problem.error = Vector<4>(1.0, -1.0, 0.0, 0.0);
    const Vector<2> correction = mpc.correction(problem);
    EXPECT_NEAR(correction(0), -0.05, 1e-9);
    EXPECT_LE(std::abs(correction(1)), 0.4);
}

TEST(DisturbanceEstimator, FindsAConstantLoad) {
    const DoublePendulum model(loadRig(PENDULUM_RIG_FILE).pendulum);
    const Vector<2> load(0.03, -0.02);
    DisturbanceEstimator estimator(model, {Vector<2>(0.4, 0.4)}, kPeriod, 0.1);
    Vector<4> state(1.0, 0.5, 4.0, 3.0);
    for (int i = 0; i < 200; ++i) {
        estimator.update(state);
        const Vector<2> torque(0.1, 0.05);
        estimator.applied(state, torque);
        state = rk4Step(model, state, torque + load, kPeriod);
    }
    EXPECT_LT((estimator.torque() - load).norm(), 2e-3);
}

TEST(Observer, FindsTheSpeedsFromNoisyEncoders) {
    const DoublePendulum model(loadRig(PENDULUM_RIG_FILE).pendulum);
    StateObserver observer(model, kPeriod);
    std::mt19937 generator(1);
    std::normal_distribution<double> noise(0.0, 0.0004);
    Vector<4> state(1.0, 2.0, 0.0, 0.0);
    double sum = 0.0;
    int count = 0;
    for (int k = 0; k < 1500; ++k) {
        const Vector<2> torque(0.2 * std::sin(0.02 * k), 0.06 * std::cos(0.03 * k));
        state = rk4Step(model, state, torque, kPeriod);
        const Vector<2> angles(state(0) + noise(generator), state(1) + noise(generator));
        if (k == 0) {
            observer.reset(angles);  // The observer starts without the speeds.
        }
        const Vector<4> wrong = observer.update(angles, torque) - state;
        if (k > 100) {
            sum += wrong.tail<2>().squaredNorm();
            ++count;
        }
    }
    // Differences of the same readings would be wrong by about 0.14 rad/s.
    EXPECT_LT(std::sqrt(sum / count), 0.1);
}

TEST(Observer, AConstantLoadDoesNotBiasTheSpeed) {
    const DoublePendulum model(loadRig(PENDULUM_RIG_FILE).pendulum);
    StateObserver observer(model, kPeriod);
    // A load that the observer is not told about, held in place by the motors.
    const Vector<2> held(-0.08, 0.05);
    const Vector<2> angles(kPi, 0.0);
    observer.reset(angles);
    for (int k = 0; k < 500; ++k) {
        observer.update(angles, held);
    }
    EXPECT_LT(observer.state().tail<2>().norm(), 0.05);  // 1 rad/s without the estimate.
    EXPECT_GT(observer.unexplained()(0), 5.0);
    EXPECT_LT(observer.unexplained()(1), -5.0);
}

/// Returns a NaN once.
class BrokenLaw final : public FeedbackLaw {
  public:
    Vector<2> correction(const TrackingProblem&) override {
        const double value = broken_ ? std::numeric_limits<double>::quiet_NaN() : 0.0;
        broken_ = false;
        return {0.0, value};
    }

  private:
    bool broken_ = true;
};

TEST(TrackingController, StaysInvalidAfterAnInvalidOutputUntilReset) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    TrackingController controller(DoublePendulum(rig.pendulum), std::make_unique<BrokenLaw>(),
                                  rig.torque_limits, kPeriod, 0.0);
    EXPECT_FALSE(controller.compute(Vector<4>::Zero(), {}).allFinite());
    EXPECT_FALSE(controller.compute(Vector<4>::Zero(), {}).allFinite());
    controller.reset();
    EXPECT_TRUE(controller.compute(Vector<4>::Zero(), {}).allFinite());
}

}  // namespace
}  // namespace pendulum
