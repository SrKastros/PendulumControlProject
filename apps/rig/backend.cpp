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
        "push",           "hang",      "swing",       "block_lower", "cut_can",
        "freeze_encoder", "slip_belt", "press_estop", "repair"};

    void apply(std::string_view name) {
        constexpr double kPush = 0.06;             // On the lower link [N m].
        constexpr hw::Micros kPushTime = 100'000;  // [us]
        if (name == "push") {
            rig_.faults.push = Vector<2>(0.0, kPush);
            push_left_ = kPushTime;
        } else if (name == "hang" || name == "swing") {
            rig_.held = !rig_.armed();
            hand_target_ = name == "hang" ? Vector<2>(0.0, 0.0) : Vector<2>(1.0, 0.4);
        } else if (name == "block_lower") {
            rig_.faults.axes[1].blocked = true;
        } else if (name == "cut_can") {
            rig_.faults.to_drive_cut = true;
            rig_.faults.from_drive_cut = true;
        } else if (name == "freeze_encoder") {
            rig_.faults.axes[0].encoder_frozen = true;
        } else if (name == "slip_belt") {
            rig_.faults.axes[1].belt_slip += 9.0 * kPi / 180.0;  // Three teeth of 120.
        } else if (name == "press_estop") {
            rig_.faults.estop_pressed = true;
        } else if (name == "repair") {
            rig_.faults = {};
            push_left_ = 0;
        }
    }

    /// A hand turns both links at up to half a turn per second to where they should be.
    void moveHand() {
        if (!rig_.held) {
            return;
        }
        constexpr double kGain = 8.0;  // [1/s]
        const Vector<2> left(wrapAngle(hand_target_(0) - rig_.state()(0)),
                             wrapAngle(hand_target_(1) - rig_.state()(1)));
        rig_.hand_speed = (kGain * left).cwiseMax(-kPi).cwiseMin(kPi);
        if (rig_.armed() || left.cwiseAbs().maxCoeff() < 0.002) {
            rig_.hand_speed.setZero();
            rig_.held = false;
        }
    }

    hw::sim::SimRig rig_;
    std::atomic<int> action_{-1};
    Vector<2> hand_target_ = Vector<2>::Zero();
    hw::Micros push_left_ = 0;
};

class Hardware final : public Backend {
  public:
    explicit Hardware(const hw::RigConfig& config)
        : drive_(config.drive),
          estop_(config.estop_chip, config.estop_line, config.estop_normally_closed) {}

    hw::MotorDrive& drive() override { return drive_; }
    hw::EstopContact& estop() override { return estop_; }
    hw::Micros now() override { return hw::monotonicMicros(); }
    void afterCycle(hw::Micros /*period*/) override {}
    bool act(const std::string& /*name*/) override { return false; }
    bool real() const override { return true; }

  private:
    hw::CanDrive drive_;
    hw::GpioEstop estop_;
};

}  // namespace

std::unique_ptr<Backend> makeSimulation(const Rig& rig, const hw::RigConfig& config) {
    return std::make_unique<Simulation>(rig, config);
}

std::unique_ptr<Backend> makeHardware(const hw::RigConfig& config) {
    return std::make_unique<Hardware>(config);
}

}  // namespace pendulum::rig
