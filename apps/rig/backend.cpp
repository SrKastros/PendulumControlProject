#include "backend.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "pendulum/hw/linux_drivers.hpp"
#include "pendulum/sim/link.hpp"
#include "pendulum/sim/sim_rig.hpp"
#ifdef PENDULUM_MJCF_FILE
#include "pendulum/sim/mujoco_plant.hpp"
#endif

namespace pendulum::rig {
namespace {

/// Drive of the simulation, with the firmware and gains of the drive file.
sim::OdriveConfig driveFor(const Rig& rig, const hw::RigConfig& config) {
    sim::OdriveConfig drive;
    drive.can = config.drive;
    drive.tuning = hw::driveTuning(rig, config);
    return drive;
}

/// Everything in this process.
class Simulation final : public Backend {
  public:
    Simulation(std::unique_ptr<sim::Plant> plant, const sim::OdriveConfig& drive)
        : rig_(std::move(plant), drive, 1) {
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

    sim::SimRig rig_;
    std::atomic<int> action_{-1};
    Vector<2> hand_target_ = Vector<2>::Zero();
    hw::Micros push_left_ = 0;
};

/// A simulator in another process.
class Linked final : public Backend {
  public:
    Linked(const hw::RigConfig& config, std::uint16_t port)
        : link_(port), drive_(link_, config.drive) {
        link_.exchange(10000, true);
    }

    hw::MotorDrive& drive() override { return drive_; }
    hw::EstopContact& estop() override { return link_; }
    hw::Micros now() override { return link_.now(); }
    void afterCycle(hw::Micros period) override { link_.exchange(period); }
    bool act(const std::string& /*name*/) override { return false; }
    bool real() const override { return false; }

  private:
    sim::LinkClient link_;
    hw::CanDrive drive_;
};

/// The real robot.
class Hardware final : public Backend {
  public:
    explicit Hardware(const hw::RigConfig& config)
        : bus_(config.drive),
          drive_(bus_, config.drive),
          estop_(config.estop_chip, config.estop_line, config.estop_normally_closed) {}

    hw::MotorDrive& drive() override { return drive_; }
    hw::EstopContact& estop() override { return estop_; }
    hw::Micros now() override { return hw::monotonicMicros(); }
    void afterCycle(hw::Micros /*period*/) override {}
    bool act(const std::string& /*name*/) override { return false; }
    bool real() const override { return true; }

  private:
    hw::SocketCanBus bus_;
    hw::CanDrive drive_;
    hw::GpioEstop estop_;
};

}  // namespace

const std::vector<std::string>& backendNames() {
#ifdef PENDULUM_MJCF_FILE
    static const std::vector<std::string> names = {"sim", "mujoco", "link", "odrive"};
#else
    static const std::vector<std::string> names = {"sim", "link", "odrive"};
#endif
    return names;
}

std::unique_ptr<Backend> makeBackend(const std::string& name, const Rig& rig,
                                     const hw::RigConfig& config, std::uint16_t link_port) {
    if (name == "sim") {
        return std::make_unique<Simulation>(
            std::make_unique<sim::EquationPlant>(DoublePendulum(rig.pendulum)),
            driveFor(rig, config));
    }
#ifdef PENDULUM_MJCF_FILE
    if (name == "mujoco") {
        return std::make_unique<Simulation>(std::make_unique<sim::MujocoPlant>(PENDULUM_MJCF_FILE),
                                            driveFor(rig, config));
    }
#endif
    if (name == "link") {
        return std::make_unique<Linked>(config, link_port);
    }
    if (name == "odrive") {
        return std::make_unique<Hardware>(config);
    }
    throw std::invalid_argument("unknown backend " + name);
}

}  // namespace pendulum::rig
