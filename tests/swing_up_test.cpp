#include "pendulum/swing_up.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/simulation.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

using test::kDegree;
using test::offUpright;

class SwingUp : public testing::Test {
  protected:
    ControllerOptions options() const {
        ControllerOptions result;
        result.swing_up_file = PENDULUM_SHIPPED_PLAN_FILE;
        result.policy_file = PENDULUM_SHIPPED_POLICY_FILE;
        return result;
    }

    /// Simulates with encoder errors and one period of delay, and checks the cable on the way.
    std::vector<Sample<4, 1>> run(const std::string& name, const Vector<4>& start, double duration,
                                  double mass = 1.0) const {
        DoublePendulumParameters actual = rig_.pendulum;
        actual.lower.mass *= mass;
        actual.lower.com_inertia *= mass;
        const auto controller = makeController(name, rig_, options());
        EncoderFeedback feedback(*controller, model_, 0.002);
        SimulationOptions<4, 1> simulation;
        simulation.duration = duration;
        simulation.limits = rig_.torque_limits;
        simulation.delay_periods = 1;
        const auto samples = simulate(DoublePendulum(actual), feedback, start, simulation);
        for (const auto& sample : samples) {
            EXPECT_LT(std::abs(sample.state(0)), rig_.shoulder_travel - 30.0 * kDegree);
            EXPECT_LT(std::abs(sample.state(2)), rig_.velocity_limit);
            if (testing::Test::HasFailure()) {
                break;
            }
        }
        return samples;
    }

    const Rig rig_ = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    const DoublePendulum model_{rig_.pendulum};
};

TEST_F(SwingUp, TheShippedPlanLeavesRoomForCorrections) {
    const SwingUpPlan plan = SwingUpPlan::load(PENDULUM_SHIPPED_PLAN_FILE, model_);
    for (std::size_t k = 0; k < plan.size(); ++k) {
        ASSERT_LE(std::abs(plan.torque(k)), 0.76 * rig_.torque_limits.max(0));
    }
    EXPECT_LT(offUpright(plan.state(plan.size())), 0.05);
}

TEST_F(SwingUp, EveryControllerReachesUprightAndStaysThere) {
    for (const std::string& name : controllerNames()) {
        for (const double mass : {0.9, 1.0, 1.1}) {
            const auto samples = run(name, Vector<4>(0.02, -0.02, 0.0, 0.0), 6.0, mass);
            for (std::size_t k = samples.size() - 1500; k < samples.size(); ++k) {
                ASSERT_LT(offUpright(samples[k].state), 5.0 * kDegree) << name << ", mass " << mass;
            }
        }
    }
}

TEST_F(SwingUp, UnwindsTheCableAndTriesAgainAfterAFall) {
    // Both links start upright, but too far off to be caught, and turning.
    for (const double speed : {-3.0, 3.0}) {
        const auto samples = run("mpc", Vector<4>(kPi - 0.2, kPi + 0.2, speed, speed), 14.0);
        EXPECT_LT(offUpright(samples.back().state), 5.0 * kDegree) << speed;
    }
}

TEST_F(SwingUp, SettleControllerCalmsBothLinks) {
    SettleController settle(model_, rig_.torque_limits, 0.002);
    SimulationOptions<4, 1> simulation;
    simulation.duration = 6.0;
    simulation.limits = rig_.torque_limits;
    const auto samples = simulate(model_, settle, Vector<4>(2.5, -1.0, 4.0, -8.0), simulation);
    EXPECT_TRUE(settle.settled());
    // The lower link may have turned over, but the shoulder is back at zero turns.
    EXPECT_LT(std::abs(samples.back().state(0)), 0.05);
    EXPECT_LT(std::abs(wrapAngle(samples.back().state(1))), 0.05);
}

TEST_F(SwingUp, FileKeepsThePlan) {
    const SwingUpPlan plan = SwingUpPlan::load(PENDULUM_SHIPPED_PLAN_FILE, model_);
    const std::string path = testing::TempDir() + "plan.json";
    plan.save(path);
    const SwingUpPlan copy = SwingUpPlan::load(path, model_);
    std::remove(path.c_str());
    EXPECT_EQ(copy.size(), plan.size());
    EXPECT_EQ(copy.state(copy.size()), plan.state(plan.size()));
}

TEST_F(SwingUp, RejectsAPlanForAnotherRig) {
    EXPECT_THROW(SwingUpPlan::load(PENDULUM_SHIPPED_PLAN_FILE, DoublePendulum(test::links())),
                 std::runtime_error);
    EXPECT_THROW(SwingUpPlan::load("no-such-file.json", model_), std::runtime_error);
    ControllerOptions slower = options();
    slower.period = 0.004;
    EXPECT_THROW(makeController("mpc", rig_, slower), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
