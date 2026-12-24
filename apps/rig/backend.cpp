#include "backend.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <optional>
#include <string_view>

#include "pendulum/hw/sim_rig.hpp"

namespace pendulum::rig {
namespace {

/// Drive settings of the simulation, with the firmware of the real drive.
hw::sim::DriveConfig driveFor(const hw::RigConfig& config) {
    hw::sim::DriveConfig drive;
    drive.firmware = config.drive.firmware;
    return drive;
}

class Simulation final : public Backend {
  public:
    Simulation(const Rig& rig, const hw::RigConfig& config)
        : rig_(hw::sim::plantFrom(rig), driveFor(config), 0.0, 1),
          two_encoders_(config.arm_encoder.has_value()) {
        rig_.run(10000);  // Lets the first frames arrive, before the drive's watchdog runs out.
    }

    hw::MotorDrive& drive() override { return rig_; }
    hw::ArmEncoder* armEncoder() override { return two_encoders_ ? &rig_ : nullptr; }
    hw::EstopContact& estop() override { return rig_; }
    hw::Micros now() override { return rig_.now(); }
    bool real() const override { return false; }

    void afterCycle(hw::Micros period) override {
        const int action = action_.exchange(-1);
        if (action >= 0) {
            apply(kActions.at(static_cast<std::size_t>(action)));
        }
        if (push_left_ > 0) {
            push_left_ -= period;
            if (push_left_ <= 0) {
                rig_.faults.push = 0.0;
            }
        }
        moveHand();
        rig_.run(period);
    }

    bool act(const std::string& name) override {
        const auto* found = std::find(kActions.begin(), kActions.end(), name);
        if (found == kActions.end()) {
            return false;
        }
        action_ = static_cast<int>(found - kActions.begin());
        return true;
    }

  private:
    static constexpr std::array<std::string_view, 8> kActions = {
        "push",           "lift",         "lower",       "cut_can",
        "freeze_encoder", "slip_encoder", "press_estop", "repair"};

    void apply(std::string_view name) {
        constexpr double kPush = 0.04;             // [N m]
        constexpr hw::Micros kPushTime = 150'000;  // [us]
        if (name == "push") {
            rig_.faults.push = kPush;
            push_left_ = kPushTime;
        } else if (name == "lift" || name == "lower") {
            rig_.held = !rig_.armed();
            hand_target_ = name == "lift" ? kPi : 0.0;
        } else if (name == "cut_can") {
            rig_.faults.to_drive_cut = true;
            rig_.faults.from_drive_cut = true;
        } else if (name == "freeze_encoder") {
            rig_.faults.motor_encoder_frozen = true;
        } else if (name == "slip_encoder") {
            rig_.faults.motor_magnet_slip += 10.0 * kPi / 180.0;
        } else if (name == "press_estop") {
            rig_.faults.estop_pressed = true;
        } else if (name == "repair") {
            rig_.faults = {};
            push_left_ = 0;
        }
    }

    /// A hand moves the arm at half a turn per second. It holds the arm upright until the motor
    /// takes over, and lets go of a lowered arm once it has stopped.
    void moveHand() {
        const double left = wrapAngle(hand_target_ - rig_.angle());
        const bool there = std::abs(left) < 0.01;
        const bool stopped = there && rig_.hand_speed == 0.0;
        rig_.hand_speed = there ? 0.0 : std::copysign(kPi, left);
        if (rig_.armed() || (stopped && hand_target_ == 0.0)) {
            rig_.held = false;
        }
    }

    hw::sim::SimRig rig_;
    bool two_encoders_;
    std::atomic<int> action_{-1};
    double hand_target_ = 0.0;
    hw::Micros push_left_ = 0;
};

class Hardware final : public Backend {
  public:
    explicit Hardware(const hw::RigConfig& config)
        : drive_(config.drive), estop_(config.estop_chip, config.estop_line) {
        if (config.arm_encoder) {
            arm_.emplace(config.arm_encoder->device, config.arm_encoder->mounting);
        }
    }

    hw::MotorDrive& drive() override { return drive_; }
    hw::ArmEncoder* armEncoder() override { return arm_ ? &*arm_ : nullptr; }
    hw::EstopContact& estop() override { return estop_; }
    hw::Micros now() override { return hw::monotonicMicros(); }
    void afterCycle(hw::Micros /*period*/) override {}
    bool act(const std::string& /*name*/) override { return false; }
    bool real() const override { return true; }

  private:
    hw::CanDrive drive_;
    hw::GpioEstop estop_;
    std::optional<hw::SpiArmEncoder> arm_;
};

}  // namespace

std::unique_ptr<Backend> makeSimulation(const Rig& rig, const hw::RigConfig& config) {
    return std::make_unique<Simulation>(rig, config);
}

std::unique_ptr<Backend> makeHardware(const hw::RigConfig& config) {
    return std::make_unique<Hardware>(config);
}

}  // namespace pendulum::rig
