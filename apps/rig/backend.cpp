#include "backend.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <optional>
#include <string_view>

#include "pendulum/hw/sim_rig.hpp"

namespace pendulum::rig {
namespace {

class Simulation final : public Backend {
  public:
    Simulation(const Rig& rig, bool two_encoders, double start)
        : rig_(hw::sim::plantFrom(rig), {}, start, 1), two_encoders_(two_encoders) {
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
        "push",           "place_up",     "place_down",  "cut_can",
        "freeze_encoder", "slip_encoder", "press_estop", "repair"};

    void apply(std::string_view name) {
        constexpr double kPush = 0.12;             // [N m]
        constexpr hw::Micros kPushTime = 150'000;  // [us]
        if (name == "push") {
            rig_.faults.push = kPush;
            push_left_ = kPushTime;
        } else if (name == "place_up") {
            rig_.place(kPi);
        } else if (name == "place_down") {
            rig_.place(0.0);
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

    hw::sim::SimRig rig_;
    bool two_encoders_;
    std::atomic<int> action_{-1};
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

std::unique_ptr<Backend> makeSimulation(const Rig& rig, bool two_encoders, double start) {
    return std::make_unique<Simulation>(rig, two_encoders, start);
}

std::unique_ptr<Backend> makeHardware(const hw::RigConfig& config) {
    return std::make_unique<Hardware>(config);
}

}  // namespace pendulum::rig
