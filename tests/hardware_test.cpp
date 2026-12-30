#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/drive_config.hpp"
#include "pendulum/hw/linux_drivers.hpp"

namespace pendulum::hw {
namespace {

// ---- Encoder

TEST(Encoder, ConvertsCountsWithZeroAndDirection) {
    EXPECT_DOUBLE_EQ(countToAngle(1000, {1000, 1}), 0.0);
    EXPECT_DOUBLE_EQ(countToAngle(5096, {1000, 1}), kPi / 2.0);
    EXPECT_DOUBLE_EQ(countToAngle(5096, {1000, -1}), -kPi / 2.0);
    EXPECT_NEAR(countToAngle(10, {16380, 1}), 14.0 / 16384.0 * 2.0 * kPi, 1e-12);
}

// ---- ODrive CAN frames, byte by byte as in the 0.5.6 protocol

TEST(CanSimple, EncodesCommands) {
    const can::Frame torque = can::setInputTorque(3, 0.25);  // 0.25f is 0x3E800000.
    EXPECT_EQ(torque.id, 0x06EU);
    EXPECT_EQ(torque.size, 4);
    EXPECT_EQ(torque.data, (std::array<std::uint8_t, 8>{0x00, 0x00, 0x80, 0x3E}));

    const can::Frame state = can::setAxisState(0, AxisState::ClosedLoop);
    EXPECT_EQ(state.id, 0x007U);
    EXPECT_EQ(state.data, (std::array<std::uint8_t, 8>{0x08}));
    EXPECT_EQ(can::estop(0).id, 0x002U);
    EXPECT_EQ(can::clearErrors(1).id, 0x038U);
}

TEST(CanDrive, SortsTheFramesByMotor) {
    CanDriveConfig config;
    config.nodes = {2, 5};
    config.mountings = {{{0, -1}, {0, 1}}};
    DriveFeedback feedback;
    AxisFeedback& first = feedback.axes[0];
    // Watchdog error 0x800, idle, encoder flag set.
    CanDrive::apply({0x041, 8, {0x00, 0x08, 0, 0, 1, 0, 1, 0}}, 10, config, feedback);
    EXPECT_EQ(first.heartbeat_time, 10);
    EXPECT_EQ(first.axis_error, 0x800U);
    EXPECT_EQ(first.state, AxisState::Idle);
    EXPECT_TRUE(first.subsystem_error);
    EXPECT_EQ(feedback.axes[1].heartbeat_time, -1);
    // "Trajectory done" in the top bit of the last byte is not an error.
    CanDrive::apply({0x041, 8, {0, 0, 0, 0, 8, 0, 0, 0x80}}, 11, config, feedback);
    EXPECT_FALSE(first.subsystem_error);
    EXPECT_EQ(first.state, AxisState::ClosedLoop);
    // Count 4096 within the turn, in the second half of the frame.
    CanDrive::apply({0x04A, 8, {1, 2, 3, 4, 0x00, 0x10, 0, 0}}, 12, config, feedback);
    CanDrive::apply({0x0AA, 8, {1, 2, 3, 4, 0x00, 0x10, 0, 0}}, 13, config, feedback);
    EXPECT_DOUBLE_EQ(first.motor_angle, -kPi / 2.0);
    EXPECT_DOUBLE_EQ(feedback.axes[1].motor_angle, kPi / 2.0);
    // 24.0f is 0x41C00000.
    CanDrive::apply({0x057, 8, {0, 0, 0xC0, 0x41}}, 14, config, feedback);
    EXPECT_DOUBLE_EQ(feedback.bus_voltage, 24.0);
    EXPECT_FALSE(feedback.foreign_sender);
}

TEST(CanDrive, IgnoresShortFramesAndOtherNodes) {
    DriveFeedback feedback;
    CanDrive::apply({0x001, 5, {}}, 10, {}, feedback);
    CanDrive::apply({0x041, 8, {}}, 10, {}, feedback);
    CanDrive::apply({0x04E, 4, {}}, 10, {}, feedback);
    EXPECT_EQ(feedback.axes[0].heartbeat_time, -1);
    EXPECT_EQ(feedback.axes[1].heartbeat_time, -1);
    EXPECT_FALSE(feedback.foreign_sender);
}

TEST(CanDrive, NoticesCommandsFromAnotherProgram) {
    for (const std::uint32_t command : {0x02U, 0x07U, 0x0EU, 0x2FU, 0x36U, 0x38U}) {
        DriveFeedback feedback;
        CanDrive::apply({command, 8, {}}, 10, {}, feedback);
        EXPECT_TRUE(feedback.foreign_sender) << command;
    }
}

TEST(CanDrive, ReportsAMissingInterface) {
    CanDriveConfig config;
    config.interface = "nocan9";
    EXPECT_THROW(SocketCanBus{config}, std::system_error);
}

// ---- Drive file

class DriveFile : public testing::Test {
  protected:
    void SetUp() override {
        std::ifstream(PENDULUM_SHIPPED_DRIVE_FILE) >> json_;
        path_ = testing::TempDir() + testing::UnitTest::GetInstance()->current_test_info()->name() +
                ".drive.json";
    }
    void TearDown() override { std::remove(path_.c_str()); }

    RigConfig load() const {
        std::ofstream(path_) << json_;
        return loadRigConfig(path_);
    }

    nlohmann::json json_;
    std::string path_;
};

TEST_F(DriveFile, ShippedFileIsValidButNotCalibrated) {
    const RigConfig config = load();
    EXPECT_FALSE(config.calibrated);
    EXPECT_EQ(config.drive.nodes, (std::array<std::uint32_t, 2>{0, 1}));
    EXPECT_EQ(config.estop_line, 26U);
    EXPECT_FALSE(config.estop_normally_closed);
}

TEST_F(DriveFile, IsCalibratedOnceBothZerosAreKnown) {
    json_["motor_encoders"][0] = {{"direction", -1}, {"zero_count", 1234}};
    EXPECT_FALSE(load().calibrated);
    json_["motor_encoders"][1]["zero_count"] = 4321;
    const RigConfig config = load();
    EXPECT_TRUE(config.calibrated);
    EXPECT_EQ(config.drive.mountings[0].direction, -1);
    EXPECT_EQ(config.drive.mountings[0].zero_count, 1234);
    EXPECT_EQ(config.drive.mountings[1].zero_count, 4321);
}

TEST_F(DriveFile, RejectsWrongValues) {
    const nlohmann::json good = json_;
    const std::vector<std::pair<const char*, nlohmann::json>> cases = {
        {"/motor_encoders/0/direction", 0},
        {"/motor_encoders/1/zero_count", 16384},
        {"/motor_encoders", nlohmann::json::array()},
        {"/odrive/node_ids", {0, 64}},
        {"/odrive/node_ids", {1, 1}},
        {"/limits/bus_min_v", 30.0},
        {"/limits/current_a", 0.0},
        {"/limits/motion_speed_rad_s", -1.0},
        {"/stop_button/gpio_line", "seventeen"},
    };
    for (const auto& [where, value] : cases) {
        json_ = good;
        json_[nlohmann::json::json_pointer(where)] = value;
        EXPECT_THROW(load(), std::runtime_error) << where;
    }
}

TEST_F(DriveFile, ALowerCurrentLowersTheTorqueLimit) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    EXPECT_DOUBLE_EQ(safetyLimits(rig, load()).torque_limit, 0.4);
    json_["limits"]["current_a"] = 2.0;
    const RigConfig config = load();
    EXPECT_NEAR(safetyLimits(rig, config).torque_limit, 2.0 * 0.023 * 3.75, 1e-12);
    EXPECT_NEAR(limitedRig(rig, config).torque_limits.max(1), 2.0 * 0.023 * 3.75, 1e-12);
    EXPECT_DOUBLE_EQ(safetyLimits(rig, config).link_speed, 16.0);
}

}  // namespace
}  // namespace pendulum::hw
