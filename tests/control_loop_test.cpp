#include "pendulum/hw/control_loop.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "pendulum/hw/ring_buffer.hpp"
#include "pendulum/hw/sim_rig.hpp"

namespace pendulum::hw {
namespace {

/// Holds the arm upright, and remembers how it was used.
class Probe final : public Controller<2, 1> {
  public:
    explicit Probe(std::vector<int>& resets) : resets_(resets), index_(resets.size()) {
        resets_.push_back(0);
    }
    Vector<1> compute(const Vector<2>& state) override {
        return Vector<1>(-0.3 * wrapAngle(state(0) - kPi) - 0.015 * state(1));
    }
    void reset() override { ++resets_[index_]; }

  private:
    std::vector<int>& resets_;
    std::size_t index_;
};

class Loop : public testing::Test {
  protected:
    Loop() {
        SafetyConfig limits;
        limits.angle_min = kPi - 0.5;
        limits.angle_max = kPi + 0.5;
        std::vector<NamedController> controllers;
        controllers.push_back({"first", std::make_unique<Probe>(resets_)});
        controllers.push_back({"second", std::make_unique<Probe>(resets_)});
        loop_ = std::make_unique<ControlLoop>(rig_, nullptr, rig_, limits, std::move(controllers));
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

    /// Lets the arm hang for the rest check, then lifts it upright by hand.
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

    sim::SimRig rig_{{}, {}, 0.0, 1};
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
    const CycleReport after = run(50);
    EXPECT_EQ(after.mode, Mode::Disarmed);
    EXPECT_EQ(after.faults & kDriveError, 0U);
    EXPECT_EQ(start().mode, Mode::Active);
}

TEST_F(Loop, ForeignSenderTrips) {
    SafetyConfig limits;
    limits.angle_max = 1.0;
    SafetySupervisor supervisor(limits);
    SupervisorInput in;
    in.now = 1000;
    in.drive.foreign_sender = true;
    supervisor.observe(in);
    supervisor.decide(0.0);
    EXPECT_TRUE((supervisor.faults() & kForeignSender) != 0);
}

TEST(ControlLoop, RejectsMissingParts) {
    sim::SimRig rig({}, {}, 0.0, 1);
    SafetyConfig limits;
    limits.angle_max = 1.0;
    EXPECT_THROW(ControlLoop(rig, nullptr, rig, limits, {}), std::invalid_argument);
    std::vector<int> resets;
    std::vector<NamedController> controllers;
    controllers.push_back({"probe", std::make_unique<Probe>(resets)});
    EXPECT_THROW(ControlLoop(rig, &rig, rig, limits, std::move(controllers)),
                 std::invalid_argument);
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
