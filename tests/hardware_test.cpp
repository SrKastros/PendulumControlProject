#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

#include "pendulum/hw/as5048a.hpp"
#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/drive_config.hpp"
#include "pendulum/hw/linux_drivers.hpp"

namespace pendulum::hw {
namespace {

// ---- AS5048A, against words from the datasheet

static_assert(as5048a::readCommand(as5048a::kAngle) == 0xFFFF);
static_assert(as5048a::readCommand(0x3FFE) == 0x7FFE);
static_assert(as5048a::readCommand(as5048a::kDiagnostics) == 0x7FFD);
static_assert(as5048a::readCommand(as5048a::kClearError) == 0x4001);

TEST(As5048a, RejectsEverySingleBitError) {
    const std::uint16_t good = 0x9234;  // Data 0x1234 has five ones, so the parity bit is set.
    ASSERT_EQ(as5048a::decodeReply(good), 0x1234);
    for (unsigned bit = 0; bit < 16; ++bit) {
        EXPECT_FALSE(as5048a::decodeReply(static_cast<std::uint16_t>(good ^ 1U << bit))) << bit;
    }
}

TEST(As5048a, RejectsTheErrorFlagAndAnOpenLine) {
    EXPECT_FALSE(as5048a::decodeReply(0xC000));  // Even parity with the error flag set.
    EXPECT_FALSE(as5048a::decodeReply(0xFFFF));  // Data line pulled high.
}

TEST(As5048a, JudgesTheMagnet) {
    EXPECT_TRUE(as5048a::magnetGood(0x0180));
    EXPECT_FALSE(as5048a::magnetGood(0x0080));  // Compensation not finished.
    EXPECT_FALSE(as5048a::magnetGood(0x0580));  // Field too strong.
    EXPECT_FALSE(as5048a::magnetGood(0x0980));  // Field too weak.
}

TEST(As5048a, NoticesADataLineStuckLow) {
    // Zero is a valid word and a valid angle, so only the magnet check can catch it.
    const auto reply = as5048a::decodeReply(0x0000);
    ASSERT_EQ(reply, 0);
    EXPECT_FALSE(as5048a::magnetGood(*reply));
}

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

TEST(CanDrive, ReadsTheCyclicFrames) {
    CanDriveConfig config;
    config.node = 2;
    config.mounting = {0, -1};
    DriveFeedback feedback;
    // Watchdog error 0x800, idle, encoder flag set.
    CanDrive::apply({0x041, 8, {0x00, 0x08, 0, 0, 1, 0, 1, 0}}, 10, config, feedback);
    EXPECT_EQ(feedback.heartbeat_time, 10);
    EXPECT_EQ(feedback.axis_error, 0x800U);
    EXPECT_EQ(feedback.state, AxisState::Idle);
    EXPECT_TRUE(feedback.subsystem_error);
    // "Trajectory done" in the top bit of the last byte is not an error.
    CanDrive::apply({0x041, 8, {0, 0, 0, 0, 8, 0, 0, 0x80}}, 11, config, feedback);
    EXPECT_FALSE(feedback.subsystem_error);
    EXPECT_EQ(feedback.state, AxisState::ClosedLoop);
    // Count 4096 within the turn, in the second half of the frame.
    CanDrive::apply({0x04A, 8, {1, 2, 3, 4, 0x00, 0x10, 0, 0}}, 12, config, feedback);
    EXPECT_DOUBLE_EQ(feedback.motor_angle, -kPi / 2.0);
    // 24.0f is 0x41C00000.
    CanDrive::apply({0x057, 8, {0, 0, 0xC0, 0x41}}, 13, config, feedback);
    EXPECT_DOUBLE_EQ(feedback.bus_voltage, 24.0);
    EXPECT_FALSE(feedback.foreign_sender);
}

TEST(CanDrive, IgnoresShortFramesAndOtherNodes) {
    DriveFeedback feedback;
    CanDrive::apply({0x001, 5, {}}, 10, {}, feedback);
    CanDrive::apply({0x021, 8, {}}, 10, {}, feedback);
    CanDrive::apply({0x02E, 4, {}}, 10, {}, feedback);
    EXPECT_EQ(feedback.heartbeat_time, -1);
    EXPECT_FALSE(feedback.foreign_sender);
}

TEST(CanDrive, NoticesCommandsFromAnotherProgram) {
    for (const std::uint32_t command : {0x02U, 0x07U, 0x0EU, 0x0FU, 0x16U, 0x18U}) {
        DriveFeedback feedback;
        CanDrive::apply({command, 8, {}}, 10, {}, feedback);
        EXPECT_TRUE(feedback.foreign_sender) << command;
    }
}

TEST(CanDrive, ReportsAMissingInterface) {
    CanDriveConfig config;
    config.interface = "nocan9";
    EXPECT_THROW(CanDrive{config}, std::system_error);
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
    EXPECT_EQ(config.elbow_encoder.device, "/dev/spidev0.0");
}

TEST_F(DriveFile, IsCalibratedOnceBothZerosAreKnown) {
    json_["motor_encoder"] = {{"direction", -1}, {"zero_count", 1234}};
    EXPECT_FALSE(load().calibrated);
    json_["elbow_encoder"]["zero_count"] = 4321;
    const RigConfig config = load();
    EXPECT_TRUE(config.calibrated);
    EXPECT_EQ(config.elbow_encoder.mounting.zero_count, 4321);
    EXPECT_EQ(config.drive.mounting.direction, -1);
    EXPECT_EQ(config.drive.mounting.zero_count, 1234);
}

TEST_F(DriveFile, RejectsWrongValues) {
    const nlohmann::json good = json_;
    const std::array<std::pair<const char*, nlohmann::json>, 7> cases = {{
        {"/motor_encoder/direction", 0},
        {"/motor_encoder/zero_count", 16384},
        {"/elbow_encoder/direction", 2},
        {"/odrive/node_id", 64},
        {"/limits/bus_min_v", 30.0},
        {"/limits/balance_window_deg", 0.0},
        {"/stop_button/gpio_line", "seventeen"},
    }};
    for (const auto& [where, value] : cases) {
        json_ = good;
        json_[nlohmann::json::json_pointer(where)] = value;
        EXPECT_THROW(load(), std::runtime_error) << where;
    }
}

TEST_F(DriveFile, LimitsStopTheMotorBeforeTheCableEnds) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const SafetyConfig full = safetyLimits(rig, load(), Window::Full);
    EXPECT_NEAR(full.shoulder_travel, 330.0 * kPi / 180.0, 1e-12);
    EXPECT_EQ(full.balance_window, 0.0);
    EXPECT_DOUBLE_EQ(full.torque_limit, 0.1);
    EXPECT_NEAR(safetyLimits(rig, load(), Window::Balance).balance_window, kPi / 6.0, 1e-12);
}

}  // namespace
}  // namespace pendulum::hw
