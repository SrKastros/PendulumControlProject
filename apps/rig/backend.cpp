#include "backend.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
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
        : rig_(DoublePendulum(rig.pendulum), driveFor(config), Vector<4>::Zero(), 1) {
        rig_.run(10000);  // Lets the first frames arrive, before the drive's watchdog runs out.
    }

    hw::MotorDrive& drive() override { return rig_; }
    hw::ElbowEncoder& elbowEncoder() override { return rig_; }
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
                rig_.faults.push.setZero();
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
    static constexpr std::array<std::string_view, 9> kActions = {
        "push",         "lift",       "lower",       "cut_can", "freeze_shoulder",
        "unplug_elbow", "slip_elbow", "press_estop", "repair"};

    void apply(std::string_view name) {
        constexpr double kPush = 0.004;            // On the lower link [N m].
        constexpr hw::Micros kPushTime = 100'000;  // [us]
        if (name == "push") {
            rig_.faults.push = Vector<2>(0.0, kPush);
            push_left_ = kPushTime;
        } else if (name == "lift" || name == "lower") {
            rig_.held = !rig_.armed();
            hand_target_ = name == "lift" ? kPi : 0.0;
        } else if (name == "cut_can") {
            rig_.faults.to_drive_cut = true;
            rig_.faults.from_drive_cut = true;
        } else if (name == "freeze_shoulder") {
            rig_.faults.motor_encoder_frozen = true;
        } else if (name == "unplug_elbow") {
            rig_.faults.elbow_encoder_open = true;
        } else if (name == "slip_elbow") {
            rig_.faults.elbow_magnet_slip += 10.0 * kPi / 180.0;
        } else if (name == "press_estop") {
            rig_.faults.estop_pressed = true;
        } else if (name == "repair") {
            rig_.faults = {};
            push_left_ = 0;
        }
    }

    /// A hand turns both links at half a turn per second. It holds them upright until the motor
    /// takes over, and lets go once they hang still. It lowers them the way they came, so the
    /// cables unwind.
    void moveHand() {
        // Hanging is at zero turns; upright is the nearest half turn.
        const double shoulder = rig_.state()(0);
        const double left = hand_target_ == 0.0 ? -shoulder : wrapAngle(hand_target_ - shoulder);
        const bool there = std::abs(left) < 0.01;
        const bool stopped = there && rig_.hand_speed == 0.0;
        rig_.hand_speed = there ? 0.0 : std::copysign(kPi, left);
        if (rig_.armed() || (stopped && hand_target_ == 0.0)) {
            rig_.held = false;
        }
    }

    hw::sim::SimRig rig_;
    std::atomic<int> action_{-1};
    double hand_target_ = 0.0;
    hw::Micros push_left_ = 0;
};

class Hardware final : public Backend {
  public:
    explicit Hardware(const hw::RigConfig& config)
        : drive_(config.drive),
          estop_(config.estop_chip, config.estop_line),
          elbow_(config.elbow_encoder.device, config.elbow_encoder.mounting) {}

    hw::MotorDrive& drive() override { return drive_; }
    hw::ElbowEncoder& elbowEncoder() override { return elbow_; }
    hw::EstopContact& estop() override { return estop_; }
    hw::Micros now() override { return hw::monotonicMicros(); }
    void afterCycle(hw::Micros /*period*/) override {}
    bool act(const std::string& /*name*/) override { return false; }
    bool real() const override { return true; }

  private:
    hw::CanDrive drive_;
    hw::GpioEstop estop_;
    hw::SpiElbowEncoder elbow_;
};

}  // namespace

std::unique_ptr<Backend> makeSimulation(const Rig& rig, const hw::RigConfig& config) {
    return std::make_unique<Simulation>(rig, config);
}

std::unique_ptr<Backend> makeHardware(const hw::RigConfig& config) {
    return std::make_unique<Hardware>(config);
}

}  // namespace pendulum::rig
