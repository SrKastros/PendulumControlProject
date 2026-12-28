#include "pendulum/hw/sim_rig.hpp"

#include <algorithm>
#include <cmath>

#include "pendulum/integrator.hpp"

namespace pendulum::hw::sim {
namespace {

constexpr double kStep = 125e-6;  // ODrive control period: 8 kHz.
constexpr Micros kStepMicros = 125;
constexpr double kCount = 2.0 * kPi / 16384.0;
constexpr double kNoise = 0.06 * kPi / 180.0;  // AS5048A noise, RMS.
constexpr double kTrackerKp = 2.0 * 1000.0;    // encoder.config.bandwidth default: 1000.
constexpr double kTrackerKi = 0.25 * kTrackerKp * kTrackerKp;
constexpr double kBusTimeConstant = 0.050;  // Guess: bus decay after the supply is cut.
constexpr Micros kFrameDelay = 250;         // Guess: bus time plus both drivers.
constexpr Micros kFrameTime = 125;          // One frame at 1 Mbit/s, rounded up.

double quantise(double angle) { return std::floor(angle / kCount) * kCount; }

}  // namespace

SimRig::SimRig(const DoublePendulum& pendulum, const DriveConfig& drive, const Vector<4>& start,
               unsigned seed)
    : pendulum_(pendulum), cfg_(drive), rng_(seed), state_(start) {
    for (std::size_t i = 0; i < kMotors; ++i) {
        axes_.at(i).seen_angle = axes_.at(i).tracked_angle = motorAngle(i);
    }
    rebootDrive();
}

bool SimRig::chance(double probability) {
    return probability > 0.0 && std::uniform_real_distribution<>(0.0, 1.0)(rng_) < probability;
}

double SimRig::motorAngle(std::size_t motor) const {
    return motor_.gear_ratio *
           (state_(static_cast<Eigen::Index>(motor)) + faults.axes.at(motor).belt_slip);
}

void SimRig::rebootDrive() {
    for (Axis& axis : axes_) {
        axis.armed = false;
        axis.error = 0;
        axis.input_torque = 0.0;
        axis.spi_error_rate = 0.0;
        axis.watchdog = std::llround(cfg_.watchdog_timeout / kStep);
        axis.motor_torque = 0.0;
    }
}

void SimRig::send(DriveAction action, const Vector<2>& torque) {
    Micros due = now_ + kFrameDelay;
    const auto put = [&](std::size_t motor, Frame frame) {
        const bool stop = frame == Frame::Action && action == DriveAction::Estop;
        if (faults.to_drive_cut || (stop && faults.stop_frames_lost)) {
            return;
        }
        if (!chance(faults.frame_loss)) {
            to_drive_.push_back(
                {due, motor, frame, action, torque(static_cast<Eigen::Index>(motor))});
        }
        due += kFrameTime;
    };
    if (action != DriveAction::Silent) {
        put(0, Frame::Action);
        put(1, Frame::Action);
    }
    if (cfg_.firmware == Firmware::V0_5_6) {
        return;
    }
    const FeedbackRequests ask = poller_.next(action, now_);
    if (ask.angle) {
        put(0, Frame::AngleRequest);
        put(1, Frame::AngleRequest);
    }
    if (ask.bus) {
        put(0, Frame::BusRequest);
    }
}

void SimRig::receive(const Command& c) {
    Axis& axis = axes_.at(c.motor);
    axis.watchdog = std::llround(cfg_.watchdog_timeout / kStep);  // Any frame feeds it.
    if (c.frame == Frame::AngleRequest) {
        from_drive_.push_back({now_ + kFrameDelay, c.motor, c.frame, wrapAngle(axis.seen_angle)});
        return;
    }
    if (c.frame == Frame::BusRequest) {
        from_drive_.push_back(
            {now_ + kFrameDelay, c.motor, c.frame, bus_ + faults.bus_voltage_offset});
        return;
    }
    if (c.action == DriveAction::Estop) {
        axis.error |= kEstop;
    }
    if (c.action == DriveAction::ClearErrors) {
        axis.error = 0;
        axis.spi_error_rate = 0.0;
    }
    if (c.action == DriveAction::EnterClosedLoop && axis.error == 0) {
        axis.armed = true;
    }
    axis.input_torque = c.torque;
}

void SimRig::run(Micros duration) {
    for (Micros end = now_ + duration; now_ < end;) {
        tick();
    }
}

void SimRig::tick() {
    now_ += kStepMicros;
    while (!to_drive_.empty() && to_drive_.front().due <= now_) {
        receive(to_drive_.front());
        to_drive_.pop_front();
    }
    if (faults.foreign_polling) {
        for (Axis& axis : axes_) {
            axis.watchdog = std::llround(cfg_.watchdog_timeout / kStep);
        }
    }

    // The button opens the relay in the supply of the drive, whatever the programs do.
    const bool cut = faults.estop_pressed;
    bus_ += ((cut ? 0.0 : 24.0) - bus_) * kStep / (cut ? kBusTimeConstant : 0.005);

    axisTick(0);
    axisTick(1);

    if (held) {
        state_.tail<2>() = hand_speed;
        state_.head<2>() += hand_speed * kStep;
    } else {
        const Vector<2> torque =
            motor_.gear_ratio * Vector<2>(axes_[0].motor_torque, axes_[1].motor_torque) +
            faults.push;
        const Vector<4> before = state_;
        state_ = rk4Step(pendulum_, state_, torque, kStep);
        for (Eigen::Index i = 0; i < 2; ++i) {
            if (faults.axes.at(static_cast<std::size_t>(i)).blocked) {
                state_(i) = before(i);
                state_(i + 2) = 0.0;
            }
        }
    }
    publish();
}

void SimRig::axisTick(std::size_t motor) {
    Axis& axis = axes_.at(motor);
    const AxisFaults& fault = faults.axes.at(motor);
    const bool v051 = cfg_.firmware == Firmware::V0_5_1;

    if (axis.watchdog > 0) {
        --axis.watchdog;
    } else {
        axis.error |= kWatchdog;
    }
    const double volts = bus_ + faults.bus_voltage_offset;
    if (volts < cfg_.undervoltage || volts > cfg_.overvoltage) {
        axis.error |= kMotorFailed;
    }
    // Errors raised so far disarm now; encoder and controller errors below remove
    // their torque in the same cycle, as in the firmware.
    if (axis.error != 0) {
        axis.armed = false;
    }

    // Motor encoder as the drive sees it.
    const double angle = motorAngle(motor);
    const bool good = !fault.encoder_open && !chance(fault.encoder_loss);
    axis.spi_error_rate += kStep * ((good ? 0.0 : 1.0) - axis.spi_error_rate);
    if (axis.spi_error_rate > (v051 ? 0.005 : 0.05)) {
        axis.error |= kEncoderFailed;
    }
    if (fault.encoder_frozen && !axis.was_frozen) {
        axis.frozen = angle;
    }
    axis.was_frozen = fault.encoder_frozen;
    if (good) {
        double seen = angle + fault.magnet_slip + std::normal_distribution<>(0.0, kNoise)(rng_);
        if (fault.encoder_frozen) {
            seen = axis.frozen;
        }
        if (fault.encoder_zero) {
            seen = 0.0;
        }
        axis.seen_angle += wrapAngle(quantise(seen) - axis.seen_angle);
    }
    // Same tracking loop as Encoder::update().
    axis.tracked_angle += kStep * axis.speed;
    const double lag = axis.seen_angle - axis.tracked_angle;
    axis.tracked_angle += kStep * kTrackerKp * lag;
    axis.speed += kStep * kTrackerKi * lag;

    const double turns = axis.speed / (2.0 * kPi);
    if (std::abs(turns) > cfg_.speed_limit * cfg_.speed_tolerance) {
        axis.error |= kControllerFailed;
    }
    if (axis.error != 0) {
        axis.armed = false;
    }

    axis.motor_torque = 0.0;
    if (!axis.armed) {
        return;
    }
    double torque = std::clamp(axis.input_torque, (-cfg_.speed_limit - turns) * cfg_.speed_gain,
                               (cfg_.speed_limit - turns) * cfg_.speed_gain);
    const double limit = cfg_.current_limit * motor_.torque_constant;
    torque = std::clamp(torque, -limit, limit);
    // A wrong rotor angle turns torque current into field current, or reverses the torque.
    axis.motor_torque = torque * std::cos(motor_.pole_pairs * (angle - axis.seen_angle));
}

void SimRig::publish() {
    while (!from_drive_.empty() && from_drive_.front().due <= now_) {
        const Reply r = from_drive_.front();
        from_drive_.pop_front();
        if (faults.from_drive_cut || chance(faults.frame_loss)) {
            continue;
        }
        if (r.frame == Frame::AngleRequest) {
            received_.axes.at(r.motor).angle_time = now_;
            received_.axes.at(r.motor).motor_angle = r.value;
        } else {
            received_.bus_time = now_;
            received_.bus_voltage = r.value;
        }
    }
    if (faults.from_drive_cut) {
        return;
    }
    const bool cyclic = cfg_.firmware == Firmware::V0_5_6;
    for (std::size_t i = 0; i < kMotors; ++i) {
        const Axis& axis = axes_.at(i);
        AxisFeedback& received = received_.axes.at(i);
        if (cyclic && now_ % 2000 == 0 && !chance(faults.frame_loss)) {
            received.angle_time = now_;
            received.motor_angle = wrapAngle(axis.seen_angle);
        }
        if (now_ % 10000 == 0 && !faults.heartbeat_cut && !chance(faults.frame_loss)) {
            received.heartbeat_time = now_;
            received.axis_error = axis.error;
            received.subsystem_error = (axis.error & (kEncoderFailed | kControllerFailed)) != 0;
            received.state = axis.armed ? AxisState::ClosedLoop : AxisState::Idle;
        }
    }
    if (cyclic && now_ % 10000 == 5000 && !chance(faults.frame_loss)) {
        received_.bus_time = now_;
        received_.bus_voltage = bus_ + faults.bus_voltage_offset;
    }
}

}  // namespace pendulum::hw::sim
