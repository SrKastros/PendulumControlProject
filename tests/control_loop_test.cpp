#include "pendulum/hw/control_loop.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/external_controller.hpp"
#include "pendulum/hw/ring_buffer.hpp"
#include "pendulum/sim/sim_rig.hpp"

namespace pendulum::hw {
namespace {

/// Follows the reference, and remembers how it was used.
class Probe final : public Controller {
  public:
    explicit Probe(std::vector<int>& resets) : resets_(resets), index_(resets.size()) {
        resets_.push_back(0);
    }
    JointCommand compute(const Vector<4>& state, const Reference& reference) override {
        return follow_->compute(state, reference);
    }
    void reset() override {
        ++resets_[index_];
        follow_->reset();
    }

  private:
    std::vector<int>& resets_;
    std::size_t index_;
    std::unique_ptr<Controller> follow_ = makeController("pid", loadRig(PENDULUM_RIG_FILE), {});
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
        loop_ = std::make_unique<ControlLoop>(model(), rig_, rig_, SafetyConfig{}, MotionLimits{},
                                              std::move(controllers));
        loop_->confirmHanging();
    }

    RobotState run(int cycles, bool operator_present = true) {
        RobotState report;
        for (int i = 0; i < cycles; ++i) {
            if (operator_present) {
                loop_->keepAlive();
            }
            report = loop_->cycle(rig_.now());
            rig_.run(4000);
        }
        return report;
    }

    RobotState start() {
        run(30);
        loop_->requestArm();
        return run(30);
    }

    sim::SimRig rig_{model(), {}, Vector<4>::Zero(), 1};
    std::vector<int> resets_;
    std::unique_ptr<ControlLoop> loop_;
};

TEST_F(Loop, ArmsOnRequestAndResetsTheController) {
    EXPECT_EQ(run(30).mode, Mode::Disarmed);
    loop_->requestArm();
    EXPECT_EQ(run(30).mode, Mode::Active);
    EXPECT_EQ(resets_, (std::vector<int>{1, 0}));
}

TEST_F(Loop, HoldsStillUntilACommandArrives) {
    ASSERT_EQ(start().mode, Mode::Active);
    run(200);
    EXPECT_LT(rig_.state().norm(), 0.02);
    ASSERT_TRUE(loop_->command({0, false, 2.0}));
    ASSERT_TRUE(loop_->command({1, false, -1.0}));
    const RobotState report = run(300);
    EXPECT_NEAR(rig_.state()(0), 2.0, 0.02);
    EXPECT_NEAR(rig_.state()(1), -1.0, 0.02);
    EXPECT_NEAR(report.reference.angle(0), 2.0, 1e-9);
}

TEST_F(Loop, TurnsBothLinksWithoutEnd) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->command({0, true, 5.0});
    loop_->command({1, true, -5.0});
    EXPECT_EQ(run(5000).mode, Mode::Active);  // 20 s are about 16 turns.
    EXPECT_GT(rig_.state()(0), 15.0 * 2.0 * kPi);
    EXPECT_LT(rig_.state()(1), -15.0 * 2.0 * kPi);
}

TEST_F(Loop, DropsCommandsWhileTheMotorsAreOffAndRejectsBadOnes) {
    loop_->command({0, false, 2.0});
    ASSERT_EQ(start().mode, Mode::Active);
    run(100);
    EXPECT_NEAR(rig_.state()(0), 0.0, 0.02);
    EXPECT_FALSE(loop_->command({2, false, 0.0}));
    EXPECT_FALSE(loop_->command({0, false, std::nan("")}));
}

TEST_F(Loop, StopsOnRequestAndStaysStopped) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->requestStop();
    const RobotState report = run(1);
    EXPECT_EQ(report.mode, Mode::Fault);
    EXPECT_EQ(report.faults, kOperatorStop);
    EXPECT_EQ(report.action, DriveAction::Estop);
    EXPECT_EQ(report.torque, Vector<2>::Zero().eval());
    loop_->requestArm();
    EXPECT_EQ(run(30).mode, Mode::Fault);
    EXPECT_FALSE(rig_.armed());
}

TEST_F(Loop, StopWinsOverArmInTheSameCycle) {
    run(30);
    loop_->requestArm();
    loop_->requestStop();
    EXPECT_EQ(run(1).mode, Mode::Fault);
}

TEST_F(Loop, StopsWhenTheOperatorScreenGoesSilent) {
    ASSERT_EQ(start().mode, Mode::Active);
    EXPECT_EQ(run(350, false).mode, Mode::Active);  // 1.4 s of silence is still allowed.
    const RobotState report = run(50, false);
    EXPECT_EQ(report.mode, Mode::Fault);
    EXPECT_TRUE((report.faults & kOperatorLost) != 0);
}

TEST_F(Loop, NeverArmsWithoutAnOperatorScreen) {
    run(30);
    run(400, false);
    loop_->requestArm();
    EXPECT_EQ(run(30, false).mode, Mode::Disarmed);
}

TEST_F(Loop, ChangesTheControllerOnlyWhileTheMotorsAreOff) {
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
    const RobotState before = run(20);
    ASSERT_EQ(before.mode, Mode::Disarmed);
    ASSERT_TRUE((before.faults & kDriveError) != 0);
    loop_->requestReset();
    loop_->confirmHanging();
    const RobotState after = run(30);
    EXPECT_EQ(after.mode, Mode::Disarmed);
    EXPECT_EQ(after.faults, kNone);
    EXPECT_EQ(start().mode, Mode::Active);
}

TEST_F(Loop, EstimatesTheStateOfBothLinksInMotion) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->command({0, true, 5.0});
    loop_->command({1, false, 2.0});
    run(150);
    for (int i = 0; i < 100; ++i) {
        const Vector<4> truth = rig_.state();
        const RobotState report = run(1);
        for (int k = 0; k < 4; ++k) {
            ASSERT_NEAR(k < 2 ? report.position(k) : report.velocity(k - 2), truth(k),
                        k < 2 ? 0.02 : 0.4);
        }
    }
}

TEST_F(Loop, LowersBothLinksAndThenStops) {
    ASSERT_EQ(start().mode, Mode::Active);
    loop_->command({0, true, 5.0});
    loop_->command({1, false, kPi});
    run(500);
    loop_->requestLower();
    EXPECT_TRUE(run(10).lowering);
    loop_->command({0, true, 5.0});  // Ignored from now on.
    RobotState report;
    for (int i = 0; i < 1000 && report.mode != Mode::Fault; ++i) {
        report = run(1);
    }
    EXPECT_EQ(report.faults, kOperatorStop);
    EXPECT_LT(std::abs(wrapAngle(rig_.state()(0))), 0.05);
    EXPECT_LT(std::abs(wrapAngle(rig_.state()(1))), 0.05);
}

// ---- Supervisor alone, with made-up readings

class Supervisor : public testing::Test {
  protected:
    static constexpr double kRatio = 3.75;

    /// One healthy cycle with both links at these angles; returns the faults.
    std::uint32_t step(double upper, double lower = 0.0) {
        input_.now += 4000;
        input_.estop_released = true;
        input_.drive.bus_time = input_.now;
        input_.drive.bus_voltage = 24.0;
        flicker_ = -flicker_;  // A working encoder never repeats one value for long.
        const std::array<double, 2> links = {upper, lower};
        for (std::size_t i = 0; i < kMotors; ++i) {
            AxisFeedback& axis = input_.drive.axes.at(i);
            axis.heartbeat_time = axis.angle_time = input_.now;
            axis.motor_angle = wrapAngle(kRatio * links.at(i) + offset_.at(i) + flicker_);
        }
        supervisor_.observe(input_);
        supervisor_.decide({});
        input_.hanging_confirmed = false;
        return supervisor_.faults();
    }

    /// Hangs both links and tells the supervisor so.
    std::uint32_t home(double upper = 0.0, double lower = 0.0) {
        for (int i = 0; i < 10; ++i) {
            step(upper, lower);
        }
        input_.hanging_confirmed = true;
        return step(upper, lower);
    }

    /// Turns the upper link slowly from the last angle to a new one.
    std::uint32_t turnTo(double target) {
        while (std::abs(target - angle_) > 0.02) {
            angle_ += std::copysign(0.02, target - angle_);
            step(angle_);
        }
        return step(target);
    }

    SafetySupervisor supervisor_{SafetyConfig{}};
    SupervisorInput input_;
    std::array<double, 2> offset_{};  ///< Where the motors stand when the links hang [rad].
    double angle_ = 0.0;
    double flicker_ = 0.0005;
};

TEST_F(Supervisor, FindsHangingWhicheverQuarterTheMotorsStandAt) {
    for (int quarter = 0; quarter < 4; ++quarter) {
        offset_ = {quarter * kPi / 2.0, -quarter * kPi / 2.0};
        supervisor_ = SafetySupervisor{SafetyConfig{}};
        EXPECT_EQ(home(), kNone);
        EXPECT_LT(supervisor_.angles().norm(), 0.001);
    }
}

TEST_F(Supervisor, MeasuresHowFarALinkIsFromHanging) {
    EXPECT_EQ(home(0.05, -0.07), kNone);  // 3 and 4 degrees askew are allowed and measured.
    EXPECT_NEAR(supervisor_.angles()(0), 0.05, 0.001);
    EXPECT_NEAR(supervisor_.angles()(1), -0.07, 0.001);
}

TEST_F(Supervisor, RefusesALinkThatHangsAskew) {
    // Between 6 and 18 degrees from hanging, no quarter of the motor turn fits.
    EXPECT_EQ(home(0.2, 0.0), kHomeUnknown | kNotHanging | kAxisUpper);
    EXPECT_EQ(home(0.0, -0.2), kHomeUnknown | kNotHanging | kAxisLower);
    EXPECT_EQ(home(), kNone);
}

TEST_F(Supervisor, CountsTurnsBothWaysWithoutEnd) {
    ASSERT_EQ(home(), kNone);
    for (const double target : {40.0, -40.0, 0.0}) {
        EXPECT_EQ(turnTo(target), kNone);
        EXPECT_NEAR(supervisor_.angles()(0), target, 0.001);
    }
}

TEST_F(Supervisor, KeepsTheTurnsThroughAFault) {
    ASSERT_EQ(home(), kNone);
    turnTo(4.0);
    input_.stop_request = true;
    step(angle_);
    input_.stop_request = false;
    ASSERT_EQ(supervisor_.mode(), Mode::Fault);
    turnTo(7.0);
    input_.reset_request = true;
    step(angle_);
    input_.reset_request = false;
    turnTo(9.0);
    EXPECT_EQ(supervisor_.mode(), Mode::Disarmed);
    EXPECT_NEAR(supervisor_.angles()(0), 9.0, 0.001);
}

TEST_F(Supervisor, NeedsAConfirmationAtTheStartAndAfterAGap) {
    EXPECT_EQ(step(0.0), kHomeUnknown);
    EXPECT_EQ(home(), kNone);
    input_.now += 60000;
    EXPECT_NE(step(0.0) & kHomeUnknown, 0U);
}

TEST_F(Supervisor, IgnoresAConfirmationWhileALinkMoves) {
    for (int i = 0; i < 100; ++i) {
        input_.hanging_confirmed = i == 50;
        step(0.004 * i);  // 1 rad/s.
    }
    EXPECT_FALSE(supervisor_.homed());
}

TEST_F(Supervisor, BadFeedbackCannotArmOrChangeHome) {
    ASSERT_EQ(home(), kNone);
    const auto start = supervisor_.angles();
    input_.now += 4000;
    input_.arm_request = true;
    auto& bad = input_.drive.axes[1];
    bad.angle_time = input_.now;
    bad.motor_angle = std::numeric_limits<double>::quiet_NaN();
    supervisor_.observe(input_);
    EXPECT_NE(supervisor_.decide({}).action, DriveAction::EnterClosedLoop);
    EXPECT_EQ(supervisor_.mode(), Mode::Disarmed);
    EXPECT_EQ(supervisor_.faults(), kMotorAngleLost | kAxisLower | kHomeUnknown);
    EXPECT_EQ(supervisor_.angles(), start);

    input_.arm_request = false;
    ASSERT_EQ(home(), kNone);
    input_.mode = static_cast<ControlMode>(99);
    input_.arm_request = true;
    EXPECT_EQ(step(0.0), kBadCommand);
    EXPECT_EQ(supervisor_.mode(), Mode::Disarmed);
}

TEST_F(Supervisor, AnOlderEncoderFrameCannotMoveTheLinkBack) {
    ASSERT_EQ(home(), kNone);
    const auto start = supervisor_.angles();
    auto& bad = input_.drive.axes[0];
    bad.angle_time -= 4000;
    bad.motor_angle += 0.25;
    supervisor_.observe(input_);
    supervisor_.decide({});
    EXPECT_EQ(supervisor_.angles(), start);
    EXPECT_EQ(supervisor_.faults(), kMotorAngleLost | kAxisUpper | kHomeUnknown);
}

TEST_F(Supervisor, AngleAgeBoundaryIsInclusive) {
    ASSERT_EQ(home(), kNone);
    const auto stamp = input_.now;
    for (const int offset : {-1, 0, 1}) {
        input_.now = stamp + SafetyConfig{}.angle_timeout + offset;
        supervisor_.observe(input_);
        supervisor_.decide({});
        EXPECT_EQ(supervisor_.faults(),
                  offset > 0 ? kMotorAngleLost | kAxisLower | kAxisUpper : kNone);
    }
}

TEST_F(Supervisor, ForeignSenderBlocksARun) {
    input_.drive.foreign_sender = true;
    EXPECT_NE(step(0.0) & kForeignSender, 0U);
}

TEST(ControlLoop, RejectsMissingParts) {
    sim::SimRig rig(model(), {}, Vector<4>::Zero(), 1);
    EXPECT_THROW(ControlLoop(model(), rig, rig, {}, {}, {}), std::invalid_argument);
    SafetyConfig bad;
    bad.off_reference = 0.0;
    EXPECT_THROW(SafetySupervisor{bad}, std::invalid_argument);
    bad = {};
    bad.home_tolerance = 0.3;  // Two quarters of a motor turn would fit the same reading.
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

/// Arms a robot whose commands come from outside and sends one command per cycle for a while.
RobotState runExternal(ControlMode allowed, const JointCommand& command, int commands, int cycles) {
    sim::SimRig rig(model(), {}, Vector<4>::Zero(), 1);
    auto owned = std::make_unique<ExternalController>(allowed, std::chrono::milliseconds(20));
    ExternalController& external = *owned;
    std::vector<NamedController> controllers;
    controllers.push_back({"external", std::move(owned)});
    ControlLoop loop(model(), rig, rig, SafetyConfig{}, MotionLimits{}, std::move(controllers));
    loop.confirmHanging();
    RobotState state;
    for (int i = 0; i < cycles; ++i) {
        loop.keepAlive();
        if (i == 30) {
            loop.requestArm();
        }
        if (i < commands) {
            external.receive(command);
        } else if (i == commands) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        state = loop.cycle(rig.now());
        rig.run(4000);
    }
    return state;
}

TEST(External, CommandFromOutsideReachesTheMotors) {
    const auto wanted = JointCommand::ofTorque(Vector<2>(0.03, -0.01));
    const RobotState state = runExternal(ControlMode::Torque, wanted, 100, 60);
    EXPECT_EQ(state.mode, Mode::Active) << faultNames(state.faults);
    EXPECT_EQ(state.requested.torque, wanted.torque);
    EXPECT_TRUE(state.command.torque.isApprox(wanted.torque));
}

TEST(External, SilenceStopsTheMotors) {
    const JointCommand zero;
    const RobotState silent = runExternal(ControlMode::Torque, zero, 60, 62);
    EXPECT_EQ(silent.mode, Mode::Fault);
    EXPECT_NE(silent.faults & kBadCommand, 0U);
    // Without any command they do not even start to turn.
    EXPECT_NE(runExternal(ControlMode::Torque, zero, 0, 60).faults & kBadCommand, 0U);
}

TEST(External, AnotherModeStopsTheMotors) {
    const auto wanted = JointCommand::ofPosition(Vector<2>::Zero());
    EXPECT_NE(runExternal(ControlMode::Torque, wanted, 100, 60).faults & kBadCommand, 0U);
    EXPECT_EQ(runExternal(ControlMode::Position, wanted, 100, 60).mode, Mode::Active);
}

TEST(Newest, ReaderSeesOnlyWholeAndNeverOlderValues) {
    Newest<Vector<2>> newest;
    newest.write(Vector<2>::Zero());
    constexpr int kValues = 200'000;
    std::jthread writer([&] {
        for (int i = 1; i <= kValues; ++i) {
            newest.write(Vector<2>::Constant(i));
        }
    });
    double last = 0.0;
    while (last < kValues) {
        const Vector<2>& value = newest.read();
        ASSERT_EQ(value(0), value(1));
        ASSERT_GE(value(0), last);
        last = value(0);
    }
}

}  // namespace
}  // namespace pendulum::hw
