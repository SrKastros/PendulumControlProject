#include "pendulum/hw/safety_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace pendulum::hw {
namespace {

bool stale(Micros now, Micros stamp, Micros limit) { return stamp < 0 || now - stamp > limit; }

bool validAngle(const AxisFeedback& axis, Micros previous) {
    return axis.angle_time >= 0 && axis.angle_time >= previous && std::isfinite(axis.motor_angle) &&
           std::isfinite(axis.motor_position);
}

constexpr std::array<std::uint32_t, kMotors> kWhere = {kAxisUpper, kAxisLower};

/// Adds a fault of one axis together with the bit that names the axis.
void raise(std::uint32_t& faults, bool condition, std::uint32_t fault, std::size_t axis) {
    if (condition) {
        faults |= fault | kWhere.at(axis);
    }
}

}  // namespace

std::string faultNames(std::uint32_t faults) {
    static constexpr std::array<std::pair<std::uint32_t, const char*>, 20> kNames = {{
        {kEstopOpen, "EstopOpen"},           {kHeartbeatLost, "HeartbeatLost"},
        {kMotorAngleLost, "MotorAngleLost"}, {kDriveError, "DriveError"},
        {kDriveNotArmed, "DriveNotArmed"},   {kEncoderJump, "EncoderJump"},
        {kEncoderFrozen, "EncoderFrozen"},   {kSpeedLimit, "SpeedLimit"},
        {kOffReference, "OffReference"},     {kBusVoltage, "BusVoltage"},
        {kLoopOverrun, "LoopOverrun"},       {kBadCommand, "BadCommand"},
        {kArmTimeout, "ArmTimeout"},         {kOperatorStop, "OperatorStop"},
        {kOperatorLost, "OperatorLost"},     {kForeignSender, "ForeignSender"},
        {kHomeUnknown, "HomeUnknown"},       {kNotHanging, "NotHanging"},
        {kAxisUpper, "AxisUpper"},           {kAxisLower, "AxisLower"},
    }};
    std::string text;
    for (const auto& [bit, name] : kNames) {
        if ((faults & bit) != 0) {
            text += (text.empty() ? "" : "+") + std::string(name);
        }
    }
    return text.empty() ? "none" : text;
}

SafetySupervisor::SafetySupervisor(const SafetyConfig& config) : cfg_(config) {
    for (const double limit :
         {cfg_.gear_ratio, cfg_.home_step, cfg_.home_tolerance, cfg_.link_speed, cfg_.motor_jump,
          cfg_.off_reference, cfg_.torque_limit, cfg_.torque_rate, cfg_.speed_filter}) {
        if (!std::isfinite(limit) || !(limit > 0.0)) {
            throw std::invalid_argument("SafetyConfig: limits must be positive");
        }
    }
    if (cfg_.home_tolerance * cfg_.gear_ratio >= 0.5 * cfg_.home_step) {
        throw std::invalid_argument("SafetyConfig: home_tolerance cannot tell the angles apart");
    }
}

Vector<2> SafetySupervisor::angles() const {
    return Vector<2>(motors_[0].angle - home_[0], motors_[1].angle - home_[1]) / cfg_.gear_ratio;
}

Vector<2> SafetySupervisor::speeds() const {
    return Vector<2>(motors_[0].speed, motors_[1].speed) / cfg_.gear_ratio;
}

void SafetySupervisor::Motor::add(double wrapped, Micros time, double filter) {
    if (time == stamp) {
        return;
    }
    if (stamp < 0) {
        angle = wrapped;
    } else {
        jump = wrapAngle(wrapped - angle);
        const double span = static_cast<double>(time - stamp) * 1e-6;
        angle += jump;
        speed += (jump / span - speed) * span / (filter + span);
        repeats = wrapped == reading ? repeats + 1 : 0;
    }
    reading = wrapped;
    stamp = time;
}

void SafetySupervisor::home() {
    homed_ = true;
    askew_ = kNone;
    for (std::size_t i = 0; i < kMotors; ++i) {
        // The encoder zero is one of the angles at which the link hangs; the others follow it.
        const double motor = motors_.at(i).angle;
        home_.at(i) = cfg_.home_step * std::round(motor / cfg_.home_step);
        const double askew = (motor - home_.at(i)) / cfg_.gear_ratio;
        raise(askew_, std::abs(askew) > cfg_.home_tolerance, kNotHanging, i);
    }
    homed_ = askew_ == kNone;
}

void SafetySupervisor::updateAngles(const SupervisorInput& in) {
    bool heard = true;
    for (std::size_t i = 0; i < kMotors; ++i) {
        const AxisFeedback& axis = in.drive.axes.at(i);
        Motor& motor = motors_.at(i);
        const bool valid = validAngle(axis, motor.stamp);
        heard = heard && valid && !stale(in.now, axis.angle_time, cfg_.home_timeout) &&
                (motor.stamp < 0 || axis.angle_time - motor.stamp <= cfg_.home_timeout);
        if (valid) {
            motor.add(axis.motor_angle, axis.angle_time, cfg_.speed_filter);
        }
    }
    homed_ = homed_ && heard;
    if (in.hanging_confirmed) {
        confirmed_ = in.now;
    }
    // The first angles may arrive some cycles after the operator's answer.
    if (mode_ == Mode::Disarmed && heard && !stale(in.now, confirmed_, cfg_.home_timeout) &&
        speeds().cwiseAbs().maxCoeff() < cfg_.arming_speed) {
        confirmed_ = -1;
        home();
    }
}

std::uint32_t SafetySupervisor::check(const SupervisorInput& in) const {
    std::uint32_t f = kNone;
    if (!in.estop_released) {
        f |= kEstopOpen;
    }
    if (!in.operator_present) {
        f |= kOperatorLost;
    }
    if (!validControlMode(static_cast<int>(in.mode))) {
        f |= kBadCommand;
    }
    if (in.drive.foreign_sender) {
        f |= kForeignSender;
    }
    if (stale(in.now, in.drive.bus_time, cfg_.bus_timeout) ||
        !(in.drive.bus_voltage >= cfg_.bus_min && in.drive.bus_voltage <= cfg_.bus_max)) {
        f |= kBusVoltage;
    }
    const Vector<2> speed = speeds();
    for (std::size_t i = 0; i < kMotors; ++i) {
        const AxisFeedback& axis = in.drive.axes.at(i);
        const Motor& motor = motors_.at(i);
        raise(f, stale(in.now, axis.heartbeat_time, cfg_.heartbeat_timeout), kHeartbeatLost, i);
        raise(f,
              !validAngle(axis, motor.stamp) || stale(in.now, axis.angle_time, cfg_.angle_timeout),
              kMotorAngleLost, i);
        raise(f, axis.axis_error != 0 || axis.subsystem_error || !std::isfinite(axis.motor_current),
              kDriveError, i);
        raise(f, std::abs(motor.jump) > cfg_.motor_jump, kEncoderJump, i);
        raise(f, motor.repeats >= cfg_.frozen_samples, kEncoderFrozen, i);
        raise(f, std::abs(speed(static_cast<Eigen::Index>(i))) > cfg_.link_speed, kSpeedLimit, i);
    }
    return f;
}

SupervisorOutput SafetySupervisor::trip(std::uint32_t faults) {
    faults_ |= faults;
    mode_ = Mode::Fault;
    torque_.setZero();
    estop_sent_ = 1;
    return {DriveAction::Estop, {}};
}

JointCommand SafetySupervisor::hold() const {
    JointCommand command;
    command.mode = run_mode_;
    command.position = angles();
    return command;
}

JointCommand SafetySupervisor::limit(const JointCommand& wanted) {
    JointCommand result = wanted;
    const double step = cfg_.torque_rate * static_cast<double>(gap_) * 1e-6;
    const Vector<2> angle = angles();
    for (Eigen::Index k = 0; k < 2; ++k) {
        const double target = std::clamp(wanted.torque(k), -cfg_.torque_limit, cfg_.torque_limit);
        torque_(k) += std::clamp(target - torque_(k), -step, step);
        result.velocity(k) = std::clamp(wanted.velocity(k), -cfg_.link_speed, cfg_.link_speed);
        result.position(k) = std::clamp(wanted.position(k), angle(k) - cfg_.off_reference,
                                        angle(k) + cfg_.off_reference);
    }
    result.torque = torque_;
    return result;
}

void SafetySupervisor::observe(const SupervisorInput& in) {
    gap_ = last_time_ < 0 ? cfg_.period : in.now - last_time_;
    last_time_ = in.now;
    arm_edge_ = in.arm_request && !last_arm_request_;
    reset_edge_ = in.reset_request && !last_reset_request_;
    last_arm_request_ = in.arm_request;
    last_reset_request_ = in.reset_request;

    input_ = in;
    updateAngles(in);
    now_bad_ = check(in);
}

SupervisorOutput SafetySupervisor::decide(const ControlRequest& request) {
    const SupervisorInput& in = input_;
    const std::uint32_t now_bad = now_bad_;
    const JointCommand zero;
    const bool overrun = gap_ <= 0 || gap_ > cfg_.max_period;
    if (in.stop_request && mode_ != Mode::Fault) {
        return trip(kOperatorStop | now_bad);
    }

    switch (mode_) {
        case Mode::Disarmed:
            // Faults are only shown here. They block arming and clear by themselves.
            faults_ = now_bad | (homed_ ? kNone : kHomeUnknown | askew_);
            // A drive whose watchdog ran out before this program started needs this to recover.
            if (reset_edge_ && in.estop_released && now_bad != kNone) {
                mode_ = Mode::Recovering;
                mode_since_ = in.now;
                return {DriveAction::ClearErrors, zero};
            }
            if (arm_edge_ && faults_ == kNone &&
                speeds().cwiseAbs().maxCoeff() < cfg_.arming_speed) {
                mode_ = Mode::Arming;
                mode_since_ = in.now;
                run_mode_ = in.mode;
                zero_sent_ = 0;
            }
            return {DriveAction::Run, zero};

        case Mode::Arming: {
            if (now_bad != kNone || overrun || !homed_) {
                return trip(now_bad | (overrun ? kLoopOverrun : 0U) | (homed_ ? 0U : kHomeUnknown));
            }
            if (in.now - mode_since_ > cfg_.arm_timeout) {
                return trip(kArmTimeout);
            }
            // The drive keeps its last torque input across arming, so zero it first.
            if (zero_sent_ < cfg_.zero_torque_cycles) {
                ++zero_sent_;
                return {DriveAction::Run, zero};
            }
            if (zero_sent_ == cfg_.zero_torque_cycles) {
                ++zero_sent_;
                return {DriveAction::EnterClosedLoop, hold()};
            }
            if (std::all_of(in.drive.axes.begin(), in.drive.axes.end(),
                            [](const auto& axis) { return axis.state == AxisState::ClosedLoop; })) {
                mode_ = Mode::Active;
                torque_.setZero();
            }
            // The axis may already run in its new mode.
            return {DriveAction::Run, hold()};
        }

        case Mode::Active: {
            std::uint32_t f = now_bad;
            if (overrun) {
                f |= kLoopOverrun;
            }
            if (!homed_) {
                f |= kHomeUnknown;
            }
            const JointCommand& wanted = request.command;
            if (wanted.mode != run_mode_) {
                f |= kBadCommand;
            }
            const Vector<2> off = angles() - request.reference;
            for (std::size_t i = 0; i < kMotors; ++i) {
                const auto k = static_cast<Eigen::Index>(i);
                raise(f, in.drive.axes.at(i).state != AxisState::ClosedLoop, kDriveNotArmed, i);
                raise(f,
                      !std::isfinite(wanted.torque(k)) || !std::isfinite(wanted.velocity(k)) ||
                          !std::isfinite(wanted.position(k)),
                      kBadCommand, i);
                raise(f, !(std::abs(off(k)) <= cfg_.off_reference), kOffReference, i);
            }
            if (f != kNone) {
                return trip(f);
            }
            return {DriveAction::Run, limit(wanted)};
        }

        case Mode::Fault:
            if (estop_sent_ < cfg_.estop_repeats) {
                ++estop_sent_;
                return {DriveAction::Estop, zero};
            }
            if (reset_edge_ && in.estop_released) {
                mode_ = Mode::Recovering;
                mode_since_ = in.now;
                return {DriveAction::ClearErrors, zero};
            }
            return {DriveAction::Silent, zero};

        case Mode::Recovering:
            if (now_bad == kNone) {
                faults_ = kNone;
                mode_ = Mode::Disarmed;
            } else if (in.now - mode_since_ > cfg_.recover_timeout) {
                return trip(now_bad);
            }
            return {DriveAction::Run, zero};
    }
    return {DriveAction::Estop, zero};
}

}  // namespace pendulum::hw
