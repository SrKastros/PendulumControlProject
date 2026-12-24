#include "pendulum/hw/safety_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pendulum/types.hpp"

namespace pendulum::hw {
namespace {

double offUpright(double angle) { return wrapAngle(angle - kPi); }

bool stale(Micros now, Micros stamp, Micros limit) { return stamp < 0 || now - stamp > limit; }

}  // namespace

std::string faultNames(std::uint32_t faults) {
    static const char* const names[] = {
        "EstopOpen",        "HeartbeatLost", "MotorAngleLost",  "DriveError",       "DriveNotArmed",
        "ElbowEncoderLost", "Magnet",        "ElbowSpeedLimit", "AngleLimit",       "SpeedLimit",
        "BusVoltage",       "LoopOverrun",   "BadCommand",      "ArmTimeout",       "EncoderFrozen",
        "OperatorStop",     "OperatorLost",  "ForeignSender",   "RestCheckMissing", "TurnsUnknown",
        "EncoderDrift"};
    std::string text;
    for (std::size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        if (faults & (1u << i)) {
            text += (text.empty() ? "" : "+") + std::string(names[i]);
        }
    }
    return text.empty() ? "none" : text;
}

SafetySupervisor::SafetySupervisor(const SafetyConfig& config)
    : cfg_(config), rest_(config.rest_shoulder, config.rest_lower, config.rest_time) {
    if (!(cfg_.shoulder_travel > 0.0) || !(cfg_.balance_window >= 0.0) ||
        !(cfg_.shoulder_speed > 0.0) || !(cfg_.elbow_speed > 0.0) || !(cfg_.lean_filter > 0.0) ||
        !(cfg_.lean_limit > 0.0)) {
        throw std::invalid_argument("SafetyConfig: limits must be positive");
    }
}

void SafetySupervisor::Joint::add(double wrapped, Micros time, double filter) {
    if (time == stamp) {
        return;
    }
    if (stamp < 0) {
        angle = wrapped;
    } else {
        const double delta = wrapAngle(wrapped - angle);
        const double span = static_cast<double>(time - stamp) * 1e-6;
        angle += delta;
        speed += (delta / span - speed) * span / (filter + span);
        repeats = wrapped == reading ? repeats + 1 : 0;
    }
    reading = wrapped;
    stamp = time;
}

void SafetySupervisor::updateAngles(const SupervisorInput& in) {
    if (stale(in.now, in.drive.angle_time, cfg_.turns_timeout)) {
        turns_known_ = false;
    }
    if (in.drive.angle_time >= 0) {
        turns_known_ = turns_known_ && in.drive.angle_time - shoulder_.stamp <= cfg_.turns_timeout;
        shoulder_.add(in.drive.motor_angle, in.drive.angle_time, cfg_.speed_filter);
    }
    if (in.cable_checked) {
        cable_checked_ = in.now;
    }
    // The first angle may arrive some cycles after the operator's answer.
    if (mode_ == Mode::Disarmed && !stale(in.now, cable_checked_, cfg_.turns_timeout) &&
        !stale(in.now, in.drive.angle_time, cfg_.angle_timeout)) {
        cable_checked_ = -1;
        turns_known_ = true;
        shoulder_.angle = wrapAngle(shoulder_.angle);
    }
    bool good = in.elbow.valid && std::isfinite(in.elbow.angle);
    if (good) {
        const double before = last_elbow_.value_or(in.elbow.angle);
        last_elbow_ = in.elbow.angle;
        good = std::abs(wrapAngle(in.elbow.angle - before)) <= cfg_.elbow_jump;
    }
    bad_elbow_ = good ? 0 : bad_elbow_ + 1;
    bad_magnet_ = good && !in.elbow.magnet_ok ? bad_magnet_ + 1 : 0;
    if (good) {
        elbow_.add(in.elbow.angle, in.now, cfg_.speed_filter);
    }
    if (mode_ == Mode::Disarmed && good && shoulder_.stamp >= 0) {
        rest_.add(shoulder_.angle, elbow_.angle, in.now);
    }
}

void SafetySupervisor::updateLean() {
    const double lower = offUpright(shoulder_.angle + elbow_.angle);
    if (mode_ != Mode::Active || gap_ <= 0 ||
        std::max(std::abs(offUpright(shoulder_.angle)), std::abs(lower)) > cfg_.lean_window) {
        lean_ = 0.0;
        return;
    }
    const double span = static_cast<double>(gap_) * 1e-6;
    lean_ += (lower - lean_) * span / (cfg_.lean_filter + span);
}

std::uint32_t SafetySupervisor::check(const SupervisorInput& in) {
    std::uint32_t f = kNone;
    const DriveFeedback& d = in.drive;

    if (!in.estop_closed) {
        f |= kEstopOpen;
    }
    if (!in.operator_present) {
        f |= kOperatorLost;
    }
    if (stale(in.now, d.heartbeat_time, cfg_.heartbeat_timeout)) {
        f |= kHeartbeatLost;
    }
    if (stale(in.now, d.angle_time, cfg_.angle_timeout)) {
        f |= kMotorAngleLost;
    }
    if (d.axis_error != 0 || d.subsystem_error) {
        f |= kDriveError;
    }
    if (d.foreign_sender) {
        f |= kForeignSender;
    }
    if (elbow_.stamp < 0 || bad_elbow_ >= cfg_.bad_samples) {
        f |= kElbowEncoderLost;
    }
    if (bad_magnet_ >= cfg_.bad_samples) {
        f |= kMagnet;
    }
    if (shoulder_.repeats >= cfg_.frozen_samples || elbow_.repeats >= cfg_.frozen_samples) {
        f |= kEncoderFrozen;
    }

    const double off_upright = std::max(std::abs(offUpright(shoulder_.angle)),
                                        std::abs(offUpright(shoulder_.angle + elbow_.angle)));
    if (std::abs(shoulder_.angle) > cfg_.shoulder_travel ||
        (cfg_.balance_window > 0.0 && off_upright > cfg_.balance_window)) {
        f |= kAngleLimit;
    }
    if (std::abs(shoulder_.speed) > cfg_.shoulder_speed) {
        f |= kSpeedLimit;
    }
    if (std::abs(elbow_.speed) > cfg_.elbow_speed) {
        f |= kElbowSpeedLimit;
    }
    if (std::abs(lean_) > cfg_.lean_limit) {
        f |= kEncoderDrift;
    }
    if (stale(in.now, d.bus_time, cfg_.bus_timeout) ||
        !(d.bus_voltage >= cfg_.bus_min && d.bus_voltage <= cfg_.bus_max)) {
        f |= kBusVoltage;
    }
    return f;
}

SupervisorOutput SafetySupervisor::trip(std::uint32_t faults) {
    faults_ |= faults;
    mode_ = Mode::Fault;
    torque_ = 0.0;
    estop_sent_ = 1;
    return {DriveAction::Estop, 0.0};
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
    updateLean();
    now_bad_ = check(in);
}

SupervisorOutput SafetySupervisor::decide(double requested_torque) {
    const SupervisorInput& in = input_;
    const std::uint32_t now_bad = now_bad_;
    const bool overrun = gap_ <= 0 || gap_ > cfg_.max_period;
    if (in.stop_request && mode_ != Mode::Fault) {
        return trip(kOperatorStop | now_bad);
    }

    switch (mode_) {
        case Mode::Disarmed:
            // Faults are only shown here. They block arming and clear by themselves.
            faults_ = now_bad | (rest_.passed() ? kNone : kRestCheckMissing) |
                      (turns_known_ ? kNone : kTurnsUnknown);
            // A drive whose watchdog ran out before this program started needs this to recover.
            if (reset_edge_ && in.estop_closed && now_bad != kNone) {
                mode_ = Mode::Recovering;
                mode_since_ = in.now;
                return {DriveAction::ClearErrors, 0.0};
            }
            if (arm_edge_ && faults_ == kNone && std::abs(shoulder_.speed) < cfg_.arming_speed &&
                std::abs(elbow_.speed) < cfg_.arming_speed) {
                mode_ = Mode::Arming;
                mode_since_ = in.now;
                zero_sent_ = 0;
                rest_.requireAgain();
            }
            return {DriveAction::Torque, 0.0};

        case Mode::Arming:
            if (now_bad != kNone || overrun) {
                return trip(now_bad | (overrun ? kLoopOverrun : 0u));
            }
            if (in.now - mode_since_ > cfg_.arm_timeout) {
                return trip(kArmTimeout);
            }
            // The drive keeps its last torque input across arming, so zero it first.
            if (zero_sent_ < cfg_.zero_torque_cycles) {
                ++zero_sent_;
                return {DriveAction::Torque, 0.0};
            }
            if (zero_sent_ == cfg_.zero_torque_cycles) {
                ++zero_sent_;
                return {DriveAction::EnterClosedLoop, 0.0};
            }
            if (in.drive.state == AxisState::ClosedLoop) {
                mode_ = Mode::Active;
                torque_ = 0.0;
            }
            return {DriveAction::Torque, 0.0};

        case Mode::Active: {
            std::uint32_t f = now_bad;
            if (overrun) {
                f |= kLoopOverrun;
            }
            if (in.drive.state != AxisState::ClosedLoop) {
                f |= kDriveNotArmed;
            }
            if (!std::isfinite(requested_torque)) {
                f |= kBadCommand;
            }
            if (f != kNone) {
                return trip(f);
            }
            const double target =
                std::clamp(requested_torque, -cfg_.torque_limit, cfg_.torque_limit);
            const double max_step = cfg_.torque_rate * static_cast<double>(gap_) * 1e-6;
            torque_ += std::clamp(target - torque_, -max_step, max_step);
            return {DriveAction::Torque, torque_};
        }

        case Mode::Fault:
            if (estop_sent_ < cfg_.estop_repeats) {
                ++estop_sent_;
                return {DriveAction::Estop, 0.0};
            }
            if (reset_edge_ && in.estop_closed) {
                mode_ = Mode::Recovering;
                mode_since_ = in.now;
                return {DriveAction::ClearErrors, 0.0};
            }
            return {DriveAction::Silent, 0.0};

        case Mode::Recovering:
            // Fallen links lie outside a balance window. That blocks arming but not the reset,
            // because they have to hang for the next rest check anyway.
            if ((now_bad & ~static_cast<std::uint32_t>(kAngleLimit)) == kNone) {
                faults_ = kNone;
                mode_ = Mode::Disarmed;
            } else if (in.now - mode_since_ > cfg_.recover_timeout) {
                return trip(now_bad);
            }
            return {DriveAction::Torque, 0.0};
    }
    return {DriveAction::Estop, 0.0};
}

}  // namespace pendulum::hw
