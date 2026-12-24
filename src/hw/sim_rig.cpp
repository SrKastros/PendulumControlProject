#include "pendulum/hw/sim_rig.hpp"

#include <algorithm>
#include <cmath>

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

SimRig::SimRig(const PlantConfig& plant, const DriveConfig& drive, double start_angle,
               unsigned seed)
    : plant_(plant),
      cfg_(drive),
      rng_(seed),
      angle_(start_angle),
      drive_angle_(start_angle),
      tracked_angle_(start_angle) {
    rebootDrive();
}

bool SimRig::chance(double probability) {
    return probability > 0.0 && std::uniform_real_distribution<>(0.0, 1.0)(rng_) < probability;
}

PlantConfig plantFrom(const Rig& rig) {
    const SinglePendulum model(rig.pendulum);
    PlantConfig plant;
    plant.inertia = model.inertia();
    plant.gravity_torque = model.gravityTorque();
    plant.damping = rig.pendulum.viscous_friction;
    plant.coulomb = rig.pendulum.coulomb_friction;
    return plant;
}

void SimRig::rebootDrive() {
    armed_ = false;
    axis_error_ = 0;
    input_torque_ = 0.0;
    spi_error_rate_ = 0.0;
    watchdog_ = std::llround(cfg_.watchdog_timeout / kStep);
    motor_torque_ = 0.0;
}

void SimRig::send(DriveAction action, double torque) {
    Micros due = now_ + kFrameDelay;
    const auto put = [&](Frame frame) {
        const bool stop = frame == Frame::Action && action == DriveAction::Estop;
        if (faults.to_drive_cut || (stop && faults.stop_frames_lost)) {
            return;
        }
        if (!chance(faults.frame_loss)) {
            to_drive_.push_back({due, frame, action, torque});
        }
        due += kFrameTime;
    };
    if (action != DriveAction::Silent) {
        put(Frame::Action);
    }
    if (cfg_.firmware == Firmware::V0_5_6) {
        return;
    }
    const FeedbackRequests ask = poller_.next(action, now_);
    if (ask.angle) {
        put(Frame::AngleRequest);
    }
    if (ask.bus) {
        put(Frame::BusRequest);
    }
}

void SimRig::receive(const Command& c) {
    watchdog_ = std::llround(cfg_.watchdog_timeout / kStep);  // Any frame feeds it.
    if (c.frame == Frame::AngleRequest) {
        from_drive_.push_back({now_ + kFrameDelay, c.frame, wrapAngle(drive_angle_)});
        return;
    }
    if (c.frame == Frame::BusRequest) {
        from_drive_.push_back({now_ + kFrameDelay, c.frame, bus_ + faults.bus_voltage_offset});
        return;
    }
    if (c.action == DriveAction::Estop) {
        axis_error_ |= kEstop;
    }
    if (c.action == DriveAction::ClearErrors) {
        axis_error_ = 0;
        spi_error_rate_ = 0.0;
    }
    if (c.action == DriveAction::EnterClosedLoop && axis_error_ == 0) {
        armed_ = true;
    }
    input_torque_ = c.torque;
}

ArmSample SimRig::read() {
    if (faults.arm_encoder_open) {
        return {};
    }
    if (faults.arm_encoder_frozen && !was_frozen_arm_) {
        frozen_arm_ = angle_;
    }
    was_frozen_arm_ = faults.arm_encoder_frozen;
    const double noise = std::normal_distribution<>(0.0, kNoise)(rng_);
    const double source = faults.arm_encoder_frozen ? frozen_arm_ : angle_ + noise;
    return {true, !faults.arm_magnet_weak, wrapAngle(quantise(source))};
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
        watchdog_ = std::llround(cfg_.watchdog_timeout / kStep);
    }

    const bool cut = faults.estop_pressed && faults.supply_cut_by_estop;
    bus_ += ((cut ? 0.0 : 24.0) - bus_) * kStep / (cut ? kBusTimeConstant : 0.005);

    driveTick();

    const double load = plant_.gravity_torque * std::sin(angle_) + plant_.damping * speed_ +
                        plant_.coulomb * std::tanh(speed_ / 0.05) - faults.push;
    speed_ += (motor_torque_ - load) / plant_.inertia * kStep;
    if (held) {
        speed_ = hand_speed;
    }
    angle_ += speed_ * kStep;
    publish();
}

void SimRig::driveTick() {
    // Endstop input: 0.5.6 raises an error only on the change to pressed, 0.5.1 while pressed.
    const bool v051 = cfg_.firmware == Firmware::V0_5_1;
    const bool pin = faults.estop_pressed && faults.estop_aux_to_drive;
    endstop_time_ = pin ? endstop_time_ + kStep : 0.0;
    const bool pressed = endstop_time_ >= cfg_.endstop_debounce;
    if (pressed && (v051 || !endstop_)) {
        axis_error_ |= kEndstop;
    }
    endstop_ = pressed;

    if (watchdog_ > 0) {
        --watchdog_;
    } else {
        axis_error_ |= kWatchdog;
    }
    const double volts = bus_ + faults.bus_voltage_offset;
    if (volts < cfg_.undervoltage || volts > cfg_.overvoltage) {
        axis_error_ |= kMotorFailed;
    }
    // Errors raised so far disarm now; encoder and controller errors below remove
    // their torque in the same cycle, as in the firmware.
    if (axis_error_ != 0) {
        armed_ = false;
    }

    // Motor encoder as the drive sees it.
    faults.motor_magnet_slip += faults.motor_magnet_drift * kStep;
    const bool good = !faults.motor_encoder_open && !chance(faults.motor_encoder_loss);
    spi_error_rate_ += kStep * ((good ? 0.0 : 1.0) - spi_error_rate_);
    if (spi_error_rate_ > (v051 ? 0.005 : 0.05)) {
        axis_error_ |= kEncoderFailed;
    }
    if (faults.motor_encoder_frozen && !was_frozen_motor_) {
        frozen_motor_ = angle_;
    }
    was_frozen_motor_ = faults.motor_encoder_frozen;
    if (good) {
        double seen =
            angle_ + faults.motor_magnet_slip + std::normal_distribution<>(0.0, kNoise)(rng_);
        if (faults.motor_encoder_frozen) {
            seen = frozen_motor_;
        }
        if (faults.motor_encoder_zero) {
            seen = 0.0;
        }
        drive_angle_ += wrapAngle(quantise(seen) - drive_angle_);
    }
    // Same tracking loop as Encoder::update().
    tracked_angle_ += kStep * drive_speed_;
    const double lag = drive_angle_ - tracked_angle_;
    tracked_angle_ += kStep * kTrackerKp * lag;
    drive_speed_ += kStep * kTrackerKi * lag;

    const double turns = drive_speed_ / (2.0 * kPi);
    if (std::abs(turns) > cfg_.speed_limit * cfg_.speed_tolerance) {
        axis_error_ |= kControllerFailed;
    }
    if (axis_error_ != 0) {
        armed_ = false;
    }

    motor_torque_ = 0.0;
    if (!armed_) {
        return;
    }
    double torque = std::clamp(input_torque_, (-cfg_.speed_limit - turns) * cfg_.speed_gain,
                               (cfg_.speed_limit - turns) * cfg_.speed_gain);
    const double limit = cfg_.current_limit * plant_.torque_constant;
    torque = std::clamp(torque, -limit, limit);
    // A wrong rotor angle turns torque current into field current, or reverses the torque.
    motor_torque_ = torque * std::cos(plant_.pole_pairs * (angle_ - drive_angle_));
}

void SimRig::publish() {
    while (!from_drive_.empty() && from_drive_.front().due <= now_) {
        const Reply r = from_drive_.front();
        from_drive_.pop_front();
        if (faults.from_drive_cut || chance(faults.frame_loss)) {
            continue;
        }
        if (r.frame == Frame::AngleRequest) {
            received_.angle_time = now_;
            received_.motor_angle = r.value;
        } else {
            received_.bus_time = now_;
            received_.bus_voltage = r.value;
        }
    }
    if (faults.from_drive_cut) {
        return;
    }
    const bool cyclic = cfg_.firmware == Firmware::V0_5_6;
    if (cyclic && now_ % 2000 == 0 && !chance(faults.frame_loss)) {
        received_.angle_time = now_;
        received_.motor_angle = wrapAngle(drive_angle_);
    }
    if (now_ % 10000 == 0 && !faults.heartbeat_cut && !chance(faults.frame_loss)) {
        received_.heartbeat_time = now_;
        received_.axis_error = axis_error_;
        received_.subsystem_error = (axis_error_ & (kEncoderFailed | kControllerFailed)) != 0;
        received_.state = armed_ ? AxisState::ClosedLoop : AxisState::Idle;
    }
    if (cyclic && now_ % 10000 == 5000 && !chance(faults.frame_loss)) {
        received_.bus_time = now_;
        received_.bus_voltage = bus_ + faults.bus_voltage_offset;
    }
}

}  // namespace pendulum::hw::sim
