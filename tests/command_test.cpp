/// The command from end to end: messages, control law of the drive, supervisor and policies.
#include "pendulum/command.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/drive_law.hpp"
#include "pendulum/hw/control_loop.hpp"
#include "pendulum/policy_controller.hpp"
#include "pendulum/sim/coordinates.hpp"
#include "pendulum/sim/sim_rig.hpp"

namespace pendulum {
namespace {

using hw::DriveAction;
using hw::DriveCommand;
using hw::Mode;
namespace can = hw::can;

using Bytes = std::array<std::uint8_t, 8>;

TEST(Contract, BindingValuesAreUpperThenLowerInSI) {
    EXPECT_EQ(kControlPeriod.count(), 4000);
    EXPECT_DOUBLE_EQ(ControllerOptions{}.period, 0.004);
    EXPECT_EQ(hw::SafetyConfig{}.period, kControlPeriod.count());
    EXPECT_FALSE(validControlMode(257));
    EXPECT_FALSE(validControlMode(-255));
    EXPECT_FALSE(validControlMode(0));
    const Vector<6> sample{8.2, -12.7, -0.4, 2.3, 0.1, -0.3};
    for (auto mode : {ControlMode::Torque, ControlMode::Velocity, ControlMode::Position}) {
        const auto command = JointCommand::fromValues(mode, sample);
        EXPECT_EQ(command.mode, mode);
        EXPECT_EQ(command.position, Vector<2>(8.2, -12.7));
        EXPECT_EQ(command.velocity, Vector<2>(-0.4, 2.3));
        EXPECT_EQ(command.torque, Vector<2>(0.1, -0.3));
        EXPECT_EQ(command.values(), sample);
    }
}

TEST(Contract, SerialHingesPreserveFullTurnsAndPower) {
    EXPECT_EQ(sim::absoluteLinks({7.5, 0.0}), Vector<2>(7.5, 7.5));
    EXPECT_EQ(sim::absoluteLinks({0.0, -9.5}), Vector<2>(0.0, -9.5));
    EXPECT_EQ(sim::serialJoints({7.5, -9.5}), Vector<2>(7.5, -17.0));
    EXPECT_EQ(sim::serialTorques({0.25, 0.0}), Vector<2>(0.25, 0.0));
    EXPECT_EQ(sim::serialTorques({0.0, -0.125}), Vector<2>(-0.125, -0.125));
    const Vector<2> rate{3.75, -4.0};
    const Vector<2> torque{-0.21, 0.37};
    EXPECT_NEAR(torque.dot(rate), sim::serialTorques(torque).dot(sim::serialJoints(rate)), 1e-14);
}

// ---- Messages, byte by byte as in the CAN database of firmware 0.5.6

TEST(CommandFrames, EncodeModesAndSetpoints) {
    const can::Frame mode = can::setControllerMode(1, ControlMode::Position);
    EXPECT_EQ(mode.id, 0x02BU);
    EXPECT_EQ(mode.size, 8);
    EXPECT_EQ(mode.data, (Bytes{3, 0, 0, 0, 1, 0, 0, 0}));  // Position, passed through.

    // 1.5f is 0x3FC00000; -2.0 turn/s and 0.05 N m are -2000 and 50 thousandths.
    const can::Frame position = can::setInputPosition(0, 1.5, -2.0, 0.05);
    EXPECT_EQ(position.id, 0x00CU);
    EXPECT_EQ(position.size, 8);
    EXPECT_EQ(position.data, (Bytes{0x00, 0x00, 0xC0, 0x3F, 0x30, 0xF8, 0x32, 0x00}));

    const can::Frame velocity = can::setInputVelocity(0, 1.5, 0.25);
    EXPECT_EQ(velocity.id, 0x00DU);
    EXPECT_EQ(velocity.data, (Bytes{0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x80, 0x3E}));
}

TEST(CommandFrames, AFeedforwardThatDoesNotFitEndsAtItsLimit) {
    const can::Frame frame = can::setInputPosition(0, 0.0, 100.0, -100.0);
    EXPECT_NEAR(can::readThousandths(frame, 4), 32.767, 1e-9);
    EXPECT_NEAR(can::readThousandths(frame, 6), -32.767, 1e-9);
}

/// Keeps what the driver sends.
class RecordingBus final : public can::Bus {
  public:
    bool write(const can::Frame& frame) override {
        frames.push_back(frame);
        return true;
    }
    std::optional<can::Received> read() override { return std::nullopt; }
    hw::Micros now() const override { return 0; }
    std::vector<can::Frame> frames;
};

TEST(CommandFrames, TheDriverSetsModeAndSetpointBeforeStarting) {
    RecordingBus bus;
    hw::CanDriveConfig config;
    config.firmware = hw::Firmware::V0_5_6;
    config.mountings = {{{4096, 1}, {4096, -1}}};
    hw::CanDrive drive(bus, config);
    DriveCommand command;
    command.action = DriveAction::EnterClosedLoop;
    command.mode = ControlMode::Position;
    command.position.setConstant(kPi);
    drive.send(command);
    ASSERT_EQ(bus.frames.size(), 6U);
    EXPECT_EQ(bus.frames[0].id, 0x00BU);
    EXPECT_EQ(bus.frames[1].id, 0x00CU);
    EXPECT_EQ(bus.frames[2].id, 0x007U);
    // Half a turn from a zero at a quarter turn, and the same against the count.
    EXPECT_DOUBLE_EQ(can::readFloat(bus.frames[1], 0), 0.75);
    EXPECT_DOUBLE_EQ(can::readFloat(bus.frames[4], 0), -0.25);
}

// ---- Control law of the drive

TEST(AxisLaw, FollowsTheCascadeOfTheFirmware) {
    const AxisTuning tuning{20.0, 0.1, 1.0, 10.0, 0.5};
    AxisLaw law;
    // 0.1 turn away asks for 2 turn/s more than the 1 turn/s that are added.
    const AxisSetpoint setpoint{ControlMode::Position, 1.1, 1.0, 0.02};
    EXPECT_NEAR(law.update(setpoint, 1.0, 0.5, tuning, 0.001), 0.02 + 0.1 * 2.5, 1e-12);
    EXPECT_NEAR(law.integral(), 1.0 * 0.001 * 2.5, 1e-12);
    EXPECT_NEAR(law.update(setpoint, 1.0, 0.5, tuning, 0.001), 0.27 + 0.0025, 1e-12);
}

TEST(AxisLaw, LimitsTorqueAndSpeedInEveryMode) {
    const AxisTuning tuning{20.0, 0.1, 1.0, 10.0, 0.5};
    AxisLaw law;
    EXPECT_DOUBLE_EQ(law.update({ControlMode::Position, 100.0, 0.0, 0.0}, 0, 0, tuning, 1e-3), 0.5);
    EXPECT_DOUBLE_EQ(law.integral(), 0.0);  // No wind-up at the limit.
    // In torque mode the torque fades to zero at the speed limit and brakes above it.
    const AxisSetpoint push{ControlMode::Torque, 0.0, 0.0, 0.4};
    EXPECT_DOUBLE_EQ(law.update(push, 0.0, 0.0, tuning, 1e-3), 0.4);
    EXPECT_NEAR(law.update(push, 0.0, 9.0, tuning, 1e-3), 0.1, 1e-12);
    EXPECT_NEAR(law.update(push, 0.0, 11.0, tuning, 1e-3), -0.1, 1e-12);
}

// ---- Every mode on the simulated rig, with encoders that are off zero and backwards

/// Follows the reference in velocity mode.
class VelocityFollower final : public Controller {
  public:
    JointCommand compute(const Vector<4>& state, const Reference& reference) override {
        return JointCommand::ofVelocity(reference.rate +
                                        10.0 * (reference.angle - state.head<2>()));
    }
    ControlMode mode() const override { return ControlMode::Velocity; }
    void reset() override {}
};

class ModesOnTheRig : public testing::TestWithParam<ControlMode> {
  protected:
    ModesOnTheRig() {
        sim::OdriveConfig drive;
        drive.can.mountings = {{{700, -1}, {15000, 1}}};
        rig_ = std::make_unique<sim::SimRig>(model_, drive, Vector<4>::Zero(), 3);
        std::vector<hw::NamedController> controllers;
        switch (GetParam()) {
            case ControlMode::Torque:
                controllers.push_back({"torque", makeController("pid", values_, {})});
                break;
            case ControlMode::Velocity:
                controllers.push_back({"velocity", std::make_unique<VelocityFollower>()});
                break;
            case ControlMode::Position:
                controllers.push_back({"position", makeController("cascade", values_, {})});
                break;
        }
        loop_ = std::make_unique<hw::ControlLoop>(model_, *rig_, *rig_, hw::SafetyConfig{},
                                                  MotionLimits{}, std::move(controllers));
        loop_->confirmHanging();
    }

    hw::RobotState run(int cycles) {
        hw::RobotState report;
        for (int i = 0; i < cycles; ++i) {
            loop_->keepAlive();
            report = loop_->cycle(rig_->now());
            rig_->run(4000);
        }
        return report;
    }

    const Rig values_ = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    const DoublePendulum model_{values_.pendulum};
    std::unique_ptr<sim::SimRig> rig_;
    std::unique_ptr<hw::ControlLoop> loop_;
};

TEST_P(ModesOnTheRig, MovesHoldsAndTurnsWithoutEnd) {
    run(30);
    loop_->requestArm();
    ASSERT_EQ(run(30).mode, Mode::Active);
    EXPECT_EQ(rig_->drive().setpoint(0).mode, GetParam());
    loop_->command({0, false, 2.0});
    loop_->command({1, false, -1.0});
    hw::RobotState report = run(500);
    EXPECT_EQ(report.command.mode, GetParam());
    EXPECT_NEAR(rig_->state()(0), 2.0, 0.03);
    EXPECT_NEAR(rig_->state()(1), -1.0, 0.03);
    // The loop knows the torque of the drive, also when the drive decides it.
    EXPECT_NEAR(report.torque(0), values_.gear_ratio * rig_->drive().motorTorque(0), 0.04);
    loop_->command({0, true, -5.0});
    loop_->command({1, true, 5.0});
    report = run(2500);
    ASSERT_EQ(report.mode, Mode::Active) << hw::faultNames(report.faults);
    EXPECT_LT(rig_->state()(0), -7.0 * 2.0 * kPi);
    EXPECT_GT(rig_->state()(1), 7.0 * 2.0 * kPi);
    EXPECT_NEAR(report.reference.angle(0), rig_->state()(0), 0.1);
}

INSTANTIATE_TEST_SUITE_P(Command, ModesOnTheRig,
                         testing::Values(ControlMode::Torque, ControlMode::Velocity,
                                         ControlMode::Position),
                         [](const auto& instance) {
                             return std::string(controlModeName(instance.param));
                         });

// ---- Supervisor

/// Asks for whatever a test wants, in position mode.
class Free final : public Controller {
  public:
    explicit Free(JointCommand& command) : command_(command) {}
    JointCommand compute(const Vector<4>&, const Reference&) override { return command_; }
    ControlMode mode() const override { return ControlMode::Position; }
    void reset() override {}

  private:
    JointCommand& command_;
};

class PositionLimits : public testing::Test {
  protected:
    PositionLimits() {
        std::vector<hw::NamedController> controllers;
        controllers.push_back({"free", std::make_unique<Free>(command_)});
        loop_ = std::make_unique<hw::ControlLoop>(model_, rig_, rig_, hw::SafetyConfig{},
                                                  MotionLimits{}, std::move(controllers));
        loop_->confirmHanging();
        run(30);
        loop_->requestArm();
        run(30);
    }
    hw::RobotState run(int cycles) {
        hw::RobotState report;
        for (int i = 0; i < cycles; ++i) {
            loop_->keepAlive();
            report = loop_->cycle(rig_.now());
            rig_.run(4000);
        }
        return report;
    }
    JointCommand command_ = JointCommand::ofPosition(Vector<2>::Zero());
    const DoublePendulum model_{loadRig(PENDULUM_SHIPPED_RIG_FILE).pendulum};
    sim::SimRig rig_{model_, {}, Vector<4>::Zero(), 1};
    std::unique_ptr<hw::ControlLoop> loop_;
};

TEST_F(PositionLimits, AFarTargetIsBroughtCloseToTheLink) {
    ASSERT_EQ(run(1).mode, Mode::Active);
    command_.position = Vector<2>(100.0, 0.0);
    run(1);
    const double turns = rig_.drive().setpoint(0).position;
    EXPECT_NEAR(turns * 2.0 * kPi / 3.75, hw::SafetyConfig{}.off_reference, 0.02);
}

TEST_F(PositionLimits, ANumberThatIsNoneStopsBothMotors) {
    ASSERT_EQ(run(1).mode, Mode::Active);
    command_.velocity(1) = std::numeric_limits<double>::quiet_NaN();
    const hw::RobotState report = run(1);
    EXPECT_EQ(report.mode, Mode::Fault);
    EXPECT_EQ(report.faults, hw::kBadCommand | hw::kAxisLower);
}

TEST_F(PositionLimits, AModeThatChangesWhileRunningStopsBothMotors) {
    ASSERT_EQ(run(1).mode, Mode::Active);
    command_ = JointCommand::ofTorque(Vector<2>::Zero());
    EXPECT_EQ(run(1).faults, static_cast<std::uint32_t>(hw::kBadCommand));
}

// ---- Policies

TEST(PolicyController, RefusesANetworkThatDoesNotFit) {
    const TorqueLimits<2> limits{Vector<2>(0.4, 0.4)};
    PolicyNetwork network;
    network.mean = Eigen::VectorXd::Zero(16);
    network.deviation = Eigen::VectorXd::Ones(16);
    network.layers = {{Eigen::MatrixXd::Zero(2, 16), Eigen::VectorXd::Zero(2)}};
    EXPECT_NO_THROW(PolicyController(network, limits, 0.004));
    EXPECT_THROW(PolicyController(network, limits, 0.002), std::invalid_argument);
    PolicyNetwork wrong = network;
    wrong.layers[0].weight = Eigen::MatrixXd::Zero(2, 15);
    EXPECT_THROW(PolicyController(wrong, limits, 0.004), std::invalid_argument);
    wrong = network;
    wrong.deviation(3) = 0.0;
    EXPECT_THROW(PolicyController(wrong, limits, 0.004), std::invalid_argument);
    EXPECT_THROW(PolicyNetwork::load(PENDULUM_SHIPPED_DRIVE_FILE), std::runtime_error);
}

TEST(PolicyController, ClampsTheActionAndRemembersIt) {
    PolicyNetwork network;
    network.mean = Eigen::VectorXd::Zero(16);
    network.deviation = Eigen::VectorXd::Ones(16);
    network.layers = {{Eigen::MatrixXd::Zero(2, 16), Eigen::Vector2d(5.0, -0.5)}};
    PolicyController controller(network, {Vector<2>(0.4, 0.4)}, 0.004);
    const JointCommand command = controller.compute(Vector<4>::Zero(), {});
    EXPECT_DOUBLE_EQ(command.torque(0), 0.4);
    EXPECT_DOUBLE_EQ(command.torque(1), -0.2);
    controller.compute(Vector<4>::Zero(), {});
    EXPECT_DOUBLE_EQ(controller.observation()(14), 1.0);
    EXPECT_DOUBLE_EQ(controller.observation()(15), -0.5);
}

}  // namespace
}  // namespace pendulum
