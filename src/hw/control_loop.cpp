#include "pendulum/hw/control_loop.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

namespace pendulum::hw {

ControlLoop::ControlLoop(MotorDrive& drive, ArmEncoder* arm, EstopContact& estop,
                         const SafetyConfig& limits, std::vector<NamedController> controllers,
                         Micros operator_timeout)
    : drive_(drive),
      arm_encoder_(arm),
      estop_(estop),
      supervisor_(limits),
      controllers_(std::move(controllers)),
      operator_timeout_(operator_timeout) {
    if (controllers_.empty() ||
        std::any_of(controllers_.begin(), controllers_.end(),
                    [](const NamedController& c) { return c.controller == nullptr; })) {
        throw std::invalid_argument("the control loop needs controllers");
    }
    if (limits.has_arm_encoder != (arm != nullptr)) {
        throw std::invalid_argument("the arm encoder does not match the supervisor limits");
    }
}

CycleReport ControlLoop::cycle(Micros now) {
    SupervisorInput in;
    in.drive = drive_.feedback();
    if (arm_encoder_ != nullptr) {
        in.arm = arm_encoder_->read();
    }
    in.now = now;
    in.estop_closed = estop_.closed();
    in.arm_request = arm_.exchange(false);
    in.reset_request = reset_.exchange(false);
    in.stop_request = stop_.exchange(false);
    if (alive_.exchange(false)) {
        last_alive_ = now;
    }
    in.operator_present = last_alive_ >= 0 && now - last_alive_ <= operator_timeout_;
    supervisor_.observe(in);

    const Mode before = supervisor_.mode();
    if (before == Mode::Active || before == Mode::Arming) {
        wanted_ = active_;  // A change asked for while running is dropped.
    } else {
        active_ = wanted_;
    }

    CycleReport report;
    if (before == Mode::Active) {
        const auto begin = std::chrono::steady_clock::now();
        const Vector<2> state(supervisor_.angle(), supervisor_.speed());
        report.requested = controllers_[active_].controller->compute(state)(0);
        const std::chrono::duration<double, std::micro> elapsed =
            std::chrono::steady_clock::now() - begin;
        report.compute_time = elapsed.count();
    }
    const SupervisorOutput out = supervisor_.decide(report.requested);
    drive_.send(out.action, out.torque);
    if (before != Mode::Active && supervisor_.mode() == Mode::Active) {
        controllers_[active_].controller->reset();
    }

    report.time = now;
    report.angle = supervisor_.angle();
    report.speed = supervisor_.speed();
    report.torque = out.torque;
    report.bus_voltage = in.drive.bus_voltage;
    report.mode = supervisor_.mode();
    report.faults = supervisor_.faults();
    report.controller = active_;
    return report;
}

bool ControlLoop::selectController(const std::string& name) {
    for (std::size_t i = 0; i < controllers_.size(); ++i) {
        if (controllers_[i].name == name) {
            wanted_ = i;
            return true;
        }
    }
    return false;
}

std::vector<std::string> ControlLoop::names() const {
    std::vector<std::string> result;
    result.reserve(controllers_.size());
    for (const NamedController& c : controllers_) {
        result.push_back(c.name);
    }
    return result;
}

const char* modeName(Mode mode) {
    switch (mode) {
        case Mode::Disarmed:
            return "disarmed";
        case Mode::Arming:
            return "arming";
        case Mode::Active:
            return "active";
        case Mode::Fault:
            return "fault";
        case Mode::Recovering:
            return "recovering";
    }
    return "unknown";
}

}  // namespace pendulum::hw
