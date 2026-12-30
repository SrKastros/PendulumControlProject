#include "pendulum/hw/control_loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace pendulum::hw {

ControlLoop::ControlLoop(const DoublePendulum& model, MotorDrive& drive, EstopContact& estop,
                         const SafetyConfig& limits, const MotionLimits& motion,
                         std::vector<NamedController> controllers, const DriveTuning& tuning,
                         Micros operator_timeout)
    : drive_(drive),
      estop_(estop),
      supervisor_(limits),
      observer_(model, static_cast<double>(limits.period) * 1e-6),
      generator_(static_cast<double>(limits.period) * 1e-6, motion),
      controllers_(std::move(controllers)),
      gear_ratio_(limits.gear_ratio),
      torque_per_ampere_(tuning.torque_constant * limits.gear_ratio),
      operator_timeout_(operator_timeout) {
    if (motion.speed >= limits.link_speed) {
        throw std::invalid_argument("planned motions must stay below the speed limit");
    }
    if (controllers_.empty() ||
        std::any_of(controllers_.begin(), controllers_.end(),
                    [](const NamedController& c) { return c.controller == nullptr; })) {
        throw std::invalid_argument("the control loop needs controllers");
    }
}

bool ControlLoop::command(const MotionCommand& motion) {
    return (motion.link == 0 || motion.link == 1) && std::isfinite(motion.value) &&
           commands_.push(motion);
}

void ControlLoop::estimate(const DriveFeedback& drive, Micros now) {
    if (!supervisor_.homed()) {
        started_ = false;
    }
    // The angles travel over CAN, so they are some milliseconds old. Move them to now.
    constexpr double kOldest = 8000.0;  // [us]
    Vector<2> angles = supervisor_.angles();
    if (started_) {
        for (Eigen::Index i = 0; i < 2; ++i) {
            const Micros stamp = drive.axes.at(static_cast<std::size_t>(i)).angle_time;
            const double age = std::clamp(static_cast<double>(now - stamp), 0.0, kOldest);
            angles(i) += observer_.state()(i + 2) * age * 1e-6;
        }
        observer_.update(angles, torque_);
    } else {
        observer_.reset(angles);
        started_ = supervisor_.homed();
    }
}

void ControlLoop::takeCommands() {
    const bool running = supervisor_.mode() == Mode::Active;
    while (const auto motion = commands_.pop()) {
        if (!running || lowering_) {
            continue;
        }
        if (motion->spin) {
            generator_.spin(motion->link, motion->value);
        } else {
            generator_.moveTo(motion->link, motion->value);
        }
    }
    const bool lower = lower_.exchange(false);
    if (!running) {
        lowering_ = false;
    } else if (lower && !lowering_) {
        lowering_ = true;
        generator_.moveTo(0, 0.0);
        generator_.moveTo(1, 0.0);
    }
}

Vector<2> ControlLoop::appliedTorque(const JointCommand& command,
                                     const DriveFeedback& drive) const {
    if (command.mode == ControlMode::Torque) {
        return command.torque;
    }
    return torque_per_ampere_ * Vector<2>(drive.axes[0].motor_current, drive.axes[1].motor_current);
}

DriveCommand ControlLoop::toMotors(const SupervisorOutput& decision,
                                   const DriveFeedback& drive) const {
    const Vector<2> measured(drive.axes[0].motor_position, drive.axes[1].motor_position);
    // The drive counts turns from its own start and the supervisor from hanging. The distance still
    // to go is the same for both.
    const Vector<2> left = decision.command.position - supervisor_.angles();
    return {decision.action, decision.command.mode, measured + gear_ratio_ * left,
            gear_ratio_ * decision.command.velocity, decision.command.torque / gear_ratio_};
}

CycleReport ControlLoop::cycle(Micros now) {
    constexpr double kDown = 0.05;  // [rad] both links this close to hanging have arrived.
    const bool down =
        lowering_ && generator_.resting() &&
        (observer_.state().head<2>() - generator_.reference().angle).cwiseAbs().maxCoeff() < kDown;
    if (supervisor_.mode() == Mode::Active || supervisor_.mode() == Mode::Arming) {
        wanted_ = active_;  // A change asked for while running is dropped.
    } else {
        active_ = wanted_;
    }
    SupervisorInput in;
    in.drive = drive_.feedback();
    in.now = now;
    in.estop_released = estop_.released();
    in.arm_request = arm_.exchange(false);
    in.reset_request = reset_.exchange(false);
    in.stop_request = stop_.exchange(false) || down;
    in.hanging_confirmed = hanging_.exchange(false);
    if (alive_.exchange(false)) {
        last_alive_ = now;
    }
    in.mode = controllers_[active_].controller->mode();
    in.operator_present = last_alive_ >= 0 && now - last_alive_ <= operator_timeout_;
    supervisor_.observe(in);
    estimate(in.drive, now);
    takeCommands();

    const Mode before = supervisor_.mode();
    CycleReport report;
    ControlRequest request;
    if (before == Mode::Active) {
        request.reference = generator_.step().angle;
        const auto begin = std::chrono::steady_clock::now();
        request.command =
            controllers_[active_].controller->compute(observer_.state(), generator_.reference());
        const std::chrono::duration<double, std::micro> elapsed =
            std::chrono::steady_clock::now() - begin;
        report.compute_time = elapsed.count();
    }
    const SupervisorOutput out = supervisor_.decide(request);
    drive_.send(toMotors(out, in.drive));
    torque_ = appliedTorque(out.command, in.drive);
    if (before != Mode::Active) {
        // The motors start by holding the links where they are.
        generator_.reset(observer_.state());
        if (supervisor_.mode() == Mode::Active) {
            controllers_[active_].controller->reset();
        }
    }

    report.time = now;
    const Vector<4>& state = observer_.state();
    report.state = {state(0), state(1), state(2), state(3)};
    report.reference = {generator_.reference().angle(0), generator_.reference().angle(1)};
    report.requested = {request.command.torque(0), request.command.torque(1)};
    report.torque = {torque_(0), torque_(1)};
    report.control = out.command.mode;
    report.bus_voltage = in.drive.bus_voltage;
    report.mode = supervisor_.mode();
    report.faults = supervisor_.faults();
    report.controller = active_;
    report.homed = supervisor_.homed();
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
