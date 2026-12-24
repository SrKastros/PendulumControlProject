#include "pendulum/hw/control_loop.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

namespace pendulum::hw {

ControlLoop::ControlLoop(const DoublePendulum& model, MotorDrive& drive, ElbowEncoder& elbow,
                         EstopContact& estop, const SafetyConfig& limits,
                         std::vector<NamedController> controllers, Micros operator_timeout)
    : drive_(drive),
      elbow_encoder_(elbow),
      estop_(estop),
      supervisor_(limits),
      observer_(model, static_cast<double>(limits.period) * 1e-6),
      settle_(model, TorqueLimits<1>{Vector<1>(limits.torque_limit)},
              static_cast<double>(limits.period) * 1e-6),
      controllers_(std::move(controllers)),
      operator_timeout_(operator_timeout) {
    if (controllers_.empty() ||
        std::any_of(controllers_.begin(), controllers_.end(),
                    [](const NamedController& c) { return c.controller == nullptr; })) {
        throw std::invalid_argument("the control loop needs controllers");
    }
}

void ControlLoop::estimate(const DriveFeedback& drive, Micros now) {
    // The shoulder angle travels over CAN, so it is older than the elbow's. Move it to now.
    const double age = drive.angle_time < 0 ? 0.0 : static_cast<double>(now - drive.angle_time);
    constexpr double kOldest = 4000.0;  // [us]
    const double shoulder =
        supervisor_.shoulder() + observer_.state()(2) * std::min(age, kOldest) * 1e-6;
    const Vector<2> angles(shoulder, shoulder + supervisor_.elbow());
    if (started_) {
        observer_.update(angles, torque_);
    } else if (drive.angle_time >= 0) {
        observer_.reset(angles);
        started_ = true;
    }
}

CycleReport ControlLoop::cycle(Micros now) {
    SupervisorInput in;
    in.drive = drive_.feedback();
    in.elbow = elbow_encoder_.read();
    in.now = now;
    in.estop_closed = estop_.closed();
    in.arm_request = arm_.exchange(false);
    in.reset_request = reset_.exchange(false);
    in.stop_request = stop_.exchange(false) || (lowering_ && settle_.settled());
    in.cable_checked = cable_.exchange(false);
    if (alive_.exchange(false)) {
        last_alive_ = now;
    }
    in.operator_present = last_alive_ >= 0 && now - last_alive_ <= operator_timeout_;
    supervisor_.observe(in);
    estimate(in.drive, now);

    const Mode before = supervisor_.mode();
    const bool lower = lower_.exchange(false);
    if (before != Mode::Active) {
        lowering_ = false;
    } else if (lower && !lowering_) {
        lowering_ = true;
        settle_.reset();
    }
    if (before == Mode::Active || before == Mode::Arming) {
        wanted_ = active_;  // A change asked for while running is dropped.
    } else {
        active_ = wanted_;
    }

    CycleReport report;
    if (before == Mode::Active) {
        const auto begin = std::chrono::steady_clock::now();
        Controller<4, 1>& controller =
            lowering_ ? static_cast<Controller<4, 1>&>(settle_) : *controllers_[active_].controller;
        report.requested = controller.compute(observer_.state())(0);
        const std::chrono::duration<double, std::micro> elapsed =
            std::chrono::steady_clock::now() - begin;
        report.compute_time = elapsed.count();
    }
    const SupervisorOutput out = supervisor_.decide(report.requested);
    drive_.send(out.action, out.torque);
    torque_ = out.torque;
    if (before != Mode::Active && supervisor_.mode() == Mode::Active) {
        controllers_[active_].controller->reset();
    }

    report.time = now;
    const Vector<4>& state = observer_.state();
    report.state = {state(0), state(1), state(2), state(3)};
    report.torque = out.torque;
    report.bus_voltage = in.drive.bus_voltage;
    report.mode = supervisor_.mode();
    report.faults = supervisor_.faults();
    report.controller = active_;
    report.lowering = lowering_;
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
