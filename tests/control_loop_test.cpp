#include "pendulum/hw/control_loop.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/ring_buffer.hpp"
#include "pendulum/hw/sim_rig.hpp"

namespace pendulum::hw {
namespace {

/// Balances both links, and remembers how it was used.
class Probe final : public Controller<4, 1> {
  public:
    explicit Probe(std::vector<int>& resets) : resets_(resets), index_(resets.size()) {
        resets_.push_back(0);
    }
    Vector<1> compute(const Vector<4>& state) override { return balance_->compute(state); }
    void reset() override {
        ++resets_[index_];
        balance_->reset();
    }

  private:
    std::vector<int>& resets_;
    std::size_t index_;
    std::unique_ptr<Controller<4, 1>> balance_ =
        makeController("pid", loadRig(PENDULUM_RIG_FILE), {});
};

const DoublePendulum& model() {
    static const DoublePendulum pendulum(loadRig(PENDULUM_RIG_FILE).pendulum);
    return pendulum;
}

class Loop : public testing::Test {
  protected:
    Loop() {
        std::vector<NamedController> controllers;
        controllers.push_back({"first", std::make_unique<Probe>(resets_)});
        controllers.push_back({"second", std::make_unique<Probe>(resets_)});
        loop_ = std::make_unique<ControlLoop>(model(), rig_, rig_, rig_, SafetyConfig{},
                                              std::move(controllers));
        loop_->confirmCable();
    }

    CycleReport run(int cycles, bool operator_present = true) {
        CycleReport report;
        for (int i = 0; i < cycles; ++i) {
            if (operator_present) {
                loop_->keepAlive();
            }
            report = loop_->cycle(rig_.now());
            rig_.run(2000);
        }
        return report;
    }

    /// Lets both links hang for the rest check, then lifts them upright by hand.
    void lift() {
        run(550);
        rig_.held = true;
        rig_.hand_speed = kPi;
        run(500);
        rig_.hand_speed = 0.0;
        run(50);
        rig_.held = false;
    }

    CycleReport start() {
        lift();
        loop_->requestArm();
        return run(50);
    }

    sim::SimRig rig_{model(), {}, Vector<4>::Zero(), 1};
    std::vector<int> resets_;
    std::unique_ptr<ControlLoop> loop_;
};

TEST_F(Loop, ArmsOnRequestAndResetsTheController) {
    lift();
    EXPECT_EQ(run(5).mode, Mode::Disarmed);
    loop_->requestArm();
    EXPECT_EQ(run(50).mode, Mode::Active);
    EXPECT_EQ(resets_, (std::vector<int>{1, 0}));
}

TEST_F(Loop, StopsOnRequestAndStaysStopped) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->requestStop();
    const CycleReport report = run(1);
    EXPECT_EQ(report.mode, Mode::Fault);
    EXPECT_EQ(report.faults, kOperatorStop);
    EXPECT_EQ(report.torque, 0.0);
    loop_->requestArm();
    EXPECT_EQ(run(50).mode, Mode::Fault);
    EXPECT_FALSE(rig_.armed());
}

TEST_F(Loop, StopWinsOverArmInTheSameCycle) {
    lift();
    loop_->requestArm();
    loop_->requestStop();
    EXPECT_EQ(run(1).mode, Mode::Fault);
}

TEST_F(Loop, StopsWhenTheOperatorScreenGoesSilent) {
    ASSERT_EQ(start().mode, Mode::Active);
    EXPECT_EQ(run(700, false).mode, Mode::Active);  // 1.4 s of silence is still allowed.
    const CycleReport report = run(100, false);
    EXPECT_EQ(report.mode, Mode::Fault);
    EXPECT_TRUE((report.faults & kOperatorLost) != 0);
}

TEST_F(Loop, NeverArmsWithoutAnOperatorScreen) {
    lift();
    run(800, false);
    loop_->requestArm();
    EXPECT_EQ(run(50, false).mode, Mode::Disarmed);
}

TEST_F(Loop, ChangesTheControllerOnlyWhileTheMotorIsOff) {
    ASSERT_EQ(start().mode, Mode::Active);
    EXPECT_TRUE(loop_->selectController("second"));
    EXPECT_EQ(run(10).controller, 0U);
    loop_->requestStop();
    run(10);
    EXPECT_EQ(run(10).controller, 0U);  // The request made while running was dropped.
    EXPECT_TRUE(loop_->selectController("second"));
    EXPECT_EQ(run(1).controller, 1U);
    EXPECT_FALSE(loop_->selectController("third"));
}

TEST_F(Loop, ResetClearsADriveThatFailedBeforeTheProgramStarted) {
    rig_.run(100000);  // The watchdog runs out because nobody sends frames.
    const CycleReport before = run(20);
    ASSERT_EQ(before.mode, Mode::Disarmed);
    ASSERT_TRUE((before.faults & kDriveError) != 0);
    loop_->requestReset();
    loop_->confirmCable();
    const CycleReport after = run(50);
    EXPECT_EQ(after.mode, Mode::Disarmed);
    EXPECT_EQ(after.faults & kDriveError, 0U);
    EXPECT_EQ(start().mode, Mode::Active);
}

TEST_F(Loop, EstimatesTheStateOfBothLinks) {
    ASSERT_EQ(start().mode, Mode::Active);
    const CycleReport report = run(500);
    // The report is one cycle older than the rig.
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(report.state[static_cast<std::size_t>(i)], rig_.state()(i), i < 2 ? 0.02 : 0.4);
    }
}

TEST_F(Loop, LowersBothLinksWithoutWindingTheCableAndThenStops) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->requestLower();
    EXPECT_TRUE(run(10).lowering);
    double farthest = 0.0;
    CycleReport report;
    for (int i = 0; i < 5000 && report.mode != Mode::Fault; ++i) {
        report = run(1);
        farthest = std::max(farthest, std::abs(rig_.state()(0)));
    }
    EXPECT_EQ(report.faults, kOperatorStop);
    EXPECT_LT(std::abs(rig_.state()(0)), 0.1);
    EXPECT_LT(std::abs(wrapAngle(rig_.state()(1))), 0.1);
    EXPECT_LT(farthest, 1.2 * kPi);
}

// ---- Supervisor alone, with made-up readings

class Supervisor : public testing::Test {
  protected:
    /// One healthy cycle with the given true angles; returns the faults.
    std::uint32_t step(double shoulder, double elbow = 0.0) {
        input_.now += 2000;
        input_.estop_closed = true;
        input_.drive.heartbeat_time = input_.now;
        input_.drive.angle_time = input_.now;
        input_.drive.bus_time = input_.now;
        input_.drive.bus_voltage = 24.0;
        flicker_ = -flicker_;  // A working encoder never repeats one value for long.
        input_.drive.motor_angle = wrapAngle(shoulder + flicker_);
        input_.elbow = {true, true, wrapAngle(elbow + flicker_)};
        supervisor_.observe(input_);
        supervisor_.decide(0.0);
        input_.cable_checked = false;
        return supervisor_.faults();
    }

    /// Turns the shoulder slowly from the last angle to a new one.
    std::uint32_t turnTo(double target) {
        while (std::abs(target - angle_) > 0.02) {
            angle_ += std::copysign(0.02, target - angle_);
            step(angle_);
        }
        return step(target);
    }

    SafetySupervisor supervisor_{SafetyConfig{}};
    SupervisorInput input_;
    double angle_ = 0.0;
    double flicker_ = 0.0005;
};

TEST_F(Supervisor, CountsTurnsBothWaysAndStopsBeforeTheCableEnds) {
    for (const double side : {1.0, -1.0}) {
        EXPECT_EQ(turnTo(side * 5.7) & kAngleLimit, 0U);
        EXPECT_NE(turnTo(side * 5.8) & kAngleLimit, 0U);
        // A full turn looks like hanging to the encoder, but not to the count.
        EXPECT_NE(turnTo(side * 2.0 * kPi) & kAngleLimit, 0U);
        EXPECT_NEAR(supervisor_.shoulder(), side * 2.0 * kPi, 0.01);
        turnTo(0.0);
    }
}

TEST_F(Supervisor, KeepsTheTurnsThroughAFault) {
    turnTo(4.0);
    input_.stop_request = true;
    step(angle_);
    input_.stop_request = false;
    ASSERT_EQ(supervisor_.mode(), Mode::Fault);
    turnTo(2.0 * kPi);
    EXPECT_NEAR(supervisor_.shoulder(), 2.0 * kPi, 0.01);
    input_.reset_request = true;
    step(angle_);
    input_.reset_request = false;
    turnTo(2.0 * kPi);
    EXPECT_NEAR(supervisor_.shoulder(), 2.0 * kPi, 0.01);
}

TEST_F(Supervisor, NeedsACableCheckBeforeTheFirstRunAndAfterAGap) {
    for (int i = 0; i < 600; ++i) {
        step(0.0);
    }
    EXPECT_EQ(step(0.0), kTurnsUnknown);
    input_.cable_checked = true;
    step(0.0);
    EXPECT_EQ(step(0.0), kNone);
    input_.now += 150000;
    EXPECT_EQ(step(0.0) & kTurnsUnknown, kTurnsUnknown);
}

TEST_F(Supervisor, RestCheckUsesTheLowerLinkAsAPlumbLine) {
    input_.cable_checked = true;
    for (int i = 0; i < 600; ++i) {
        step(0.1, 0.0);  // The shoulder is allowed this error, the lower link is not.
    }
    EXPECT_EQ(supervisor_.faults(), kRestCheckMissing);
    for (int i = 0; i < 600; ++i) {
        step(0.1, -0.1);  // Friction holds the upper link; the lower one hangs straight.
    }
    EXPECT_EQ(supervisor_.faults(), kNone);
}

TEST_F(Supervisor, IgnoresOneJumpOfTheElbowEncoder) {
    turnTo(0.1);
    step(angle_, 0.0);
    step(angle_, 2.0);
    EXPECT_NEAR(supervisor_.elbow(), 0.0, 0.01);
    EXPECT_EQ(step(angle_, 0.0) & kElbowEncoderLost, 0U);
}

TEST_F(Supervisor, ForeignSenderBlocksARun) {
    input_.drive.foreign_sender = true;
    EXPECT_NE(step(0.0) & kForeignSender, 0U);
}

TEST(ControlLoop, RejectsMissingParts) {
    sim::SimRig rig(model(), {}, Vector<4>::Zero(), 1);
    EXPECT_THROW(ControlLoop(model(), rig, rig, rig, {}, {}), std::invalid_argument);
    SafetyConfig bad;
    bad.shoulder_travel = 0.0;
    EXPECT_THROW(SafetySupervisor{bad}, std::invalid_argument);
}

TEST(RingBuffer, KeepsOrderAndDropsWhenFull) {
    RingBuffer<int, 4> buffer;
    EXPECT_FALSE(buffer.pop());
    EXPECT_TRUE(buffer.push(1));
    EXPECT_TRUE(buffer.push(2));
    EXPECT_TRUE(buffer.push(3));
    EXPECT_FALSE(buffer.push(4));
    EXPECT_EQ(buffer.dropped(), 1U);
    EXPECT_EQ(buffer.pop(), 1);
    EXPECT_TRUE(buffer.push(5));
    EXPECT_EQ(buffer.pop(), 2);
    EXPECT_EQ(buffer.pop(), 3);
    EXPECT_EQ(buffer.pop(), 5);
}

TEST(RingBuffer, PassesEveryItemBetweenThreads) {
    constexpr int kItems = 100000;
    RingBuffer<int, 64> buffer;
    std::thread writer([&buffer] {
        for (int i = 0; i < kItems;) {
            if (buffer.push(i)) {
                ++i;
            }
        }
    });
    for (int expected = 0; expected < kItems;) {
        if (const auto item = buffer.pop()) {
            ASSERT_EQ(*item, expected);
            ++expected;
        }
    }
    writer.join();
}

}  // namespace
}  // namespace pendulum::hw
