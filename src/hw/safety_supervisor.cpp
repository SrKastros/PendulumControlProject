#include "pendulum/hw/safety_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pendulum/types.hpp"

namespace pendulum::hw {
namespace {

bool stale(Micros now, Micros stamp, Micros limit) { return stamp < 0 || now - stamp > limit; }

}  // namespace

std::string faultNames(std::uint32_t faults) {
    static const char* const names[] = {
        "EstopOpen",      "HeartbeatLost", "MotorAngleLost",   "DriveError",      "DriveNotArmed",
        "ArmEncoderLost", "Magnet",        "EncodersDisagree", "AngleLimit",      "SpeedLimit",
        "BusVoltage",     "LoopOverrun",   "BadCommand",       "ArmTimeout",      "EncoderFrozen",
        "OperatorStop",   "OperatorLost",  "ForeignSender",    "RestCheckMissing"};
    std::string text;
    for (std::size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        if (faults & (1u << i)) {
            text += (text.empty() ? "" : "+") + std::string(names[i]);
        }
    }
    return text.empty() ? "none" : text;
}

SafetySupervisor::SafetySupervisor(const SafetyConfig& config)
    : cfg_(config), rest_(config.rest_tolerance, config.rest_time) {
    if (!(cfg_.angle_min < cfg_.angle_max)) {
        throw std::invalid_argument("SafetyConfig: set angle_min below angle_max");
    }
}

void SafetySupervisor::FrozenCheck::add(double reading, Micros time) {
    if (time == stamp) {
        return;
    }
    repeats = stamp >= 0 && reading == value ? repeats + 1 : 0;
    value = reading;
    stamp = time;
}

double SafetySupervisor::nearestTurn(double angle) const {
    const double middle = 0.5 * (cfg_.angle_min + cfg_.angle_max);
    return middle + wrapAngle(angle - middle);
}

void SafetySupervisor::track(double angle, Micros stamp) {
    if (!have_angle_) {
        angle_ = angle;
        have_angle_ = true;
    } else if (stamp > angle_time_) {
        const double delta = wrapAngle(angle - angle_);
        const double span = static_cast<double>(stamp - angle_time_) * 1e-6;
        angle_ += delta;
        speed_ += (delta / span - speed_) * span / (cfg_.speed_filter + span);
        if (mode_ == Mode::Disarmed) {
            rest_.add(wrapAngle(angle), stamp);
        }
    }
    angle_time_ = stamp;
    if (mode_ != Mode::Arming && mode_ != Mode::Active) {
        // Upright can be reached from either side and reads +180 or -180 degrees. Until a run
        // starts, count the turn closest to the middle of the allowed window.
        angle_ = nearestTurn(angle_);
    }
}

void SafetySupervisor::updateAngle(const SupervisorInput& in) {
    if (in.drive.angle_time >= 0) {
        motor_frozen_.add(in.drive.motor_angle, in.drive.angle_time);
    }
    if (!cfg_.has_arm_encoder) {
        if (in.drive.angle_time >= 0) {
            track(in.drive.motor_angle, in.drive.angle_time);
        }
        return;
    }
    const bool good = in.arm.valid && std::isfinite(in.arm.angle);
    bad_arm_ = good ? 0 : bad_arm_ + 1;
    bad_magnet_ = good && !in.arm.magnet_ok ? bad_magnet_ + 1 : 0;
    if (!good) {
        return;
    }
    arm_frozen_.add(in.arm.angle, in.now);
    track(in.arm.angle, in.now);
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
    if (cfg_.has_arm_encoder && (!have_angle_ || bad_arm_ >= cfg_.bad_samples)) {
        f |= kArmEncoderLost;
    }
    if (bad_magnet_ >= cfg_.bad_samples) {
        f |= kMagnet;
    }

    if (motor_frozen_.repeats >= cfg_.frozen_samples ||
        arm_frozen_.repeats >= cfg_.frozen_samples) {
        f |= kEncoderFrozen;
    }

    const bool comparable =
        cfg_.has_arm_encoder && have_angle_ && bad_arm_ == 0 && d.angle_time >= 0;
    if (comparable) {
        const bool apart = std::abs(wrapAngle(angle_ - d.motor_angle)) > cfg_.max_disagreement;
        disagree_ = apart ? disagree_ + 1 : 0;
    }
    if (disagree_ >= cfg_.bad_samples) {
        f |= kEncodersDisagree;
    }

    if (angle_ < cfg_.angle_min || angle_ > cfg_.angle_max) {
        f |= kAngleLimit;
    }
    if (std::abs(speed_) > cfg_.speed_limit) {
        f |= kSpeedLimit;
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
    updateAngle(in);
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
            faults_ = now_bad | (rest_.passed() ? kNone : kRestCheckMissing);
            // A drive whose watchdog ran out before this program started needs this to recover.
            if (reset_edge_ && in.estop_closed && now_bad != kNone) {
                mode_ = Mode::Recovering;
                mode_since_ = in.now;
                return {DriveAction::ClearErrors, 0.0};
            }
            if (arm_edge_ && faults_ == kNone && std::abs(speed_) < cfg_.arming_speed) {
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
            // A fallen arm lies outside a balance window. That blocks arming but not the reset,
            // because the arm has to hang for the next rest check anyway.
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
