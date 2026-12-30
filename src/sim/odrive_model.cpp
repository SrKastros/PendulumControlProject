#include "pendulum/sim/odrive_model.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace pendulum::sim {
namespace {

using hw::AxisState;
using hw::Firmware;
using hw::kCountsPerTurn;
using hw::kMotors;
namespace can = hw::can;

constexpr double kSeconds = 1e-6 * static_cast<double>(OdriveModel::kStep);
constexpr double kCount = 2.0 * kPi / kCountsPerTurn;
constexpr double kTrackerKp = 2.0 * 1000.0;  // encoder.config.bandwidth default: 1000.
constexpr double kTrackerKi = 0.25 * kTrackerKp * kTrackerKp;
constexpr double kSupply = 24.0;            // [V]
constexpr double kBusTimeConstant = 0.050;  // Guess: bus decay after the supply is cut.
constexpr double kBusRise = 0.005;          // Guess.

/// Position of a count within its turn.
std::int32_t inTurn(std::int64_t count) {
    const std::int64_t rest = count % kCountsPerTurn;
    return static_cast<std::int32_t>(rest < 0 ? rest + kCountsPerTurn : rest);
}

/// Shortest way between two counts of one turn.
std::int64_t shortest(std::int64_t difference) {
    const std::int64_t rest = inTurn(difference);
    return rest > kCountsPerTurn / 2 ? rest - kCountsPerTurn : rest;
}

}  // namespace

OdriveModel::OdriveModel(const OdriveConfig& config, const Vector<2>& links, unsigned seed)
    : cfg_(config), rng_(seed) {
    for (std::size_t i = 0; i < kMotors; ++i) {
        // The firmware starts at zero and moves to the first absolute angle by the shorter way.
        const double angle = rawAngle(i, links(static_cast<Eigen::Index>(i)), {});
        axes_.at(i).shadow = shortest(static_cast<std::int64_t>(std::floor(angle / kCount)));
        axes_.at(i).tracked = static_cast<double>(axes_.at(i).shadow) / kCountsPerTurn;
    }
    reboot();
}

bool OdriveModel::chance(double probability) {
    return probability > 0.0 && std::uniform_real_distribution<>(0.0, 1.0)(rng_) < probability;
}

double OdriveModel::rawAngle(std::size_t motor, double link, const AxisFaults& fault) const {
    const hw::EncoderMounting& mounting = cfg_.can.mountings.at(motor);
    return mounting.direction * cfg_.tuning.gear_ratio * (link + fault.belt_slip) +
           mounting.zero_count * kCount;
}

void OdriveModel::reboot() {
    for (Axis& axis : axes_) {
        axis.armed = false;
        axis.error = 0;
        axis.setpoint = {};
        axis.law.reset();
        axis.spi_error_rate = 0.0;
        axis.watchdog = std::llround(cfg_.watchdog_timeout / kSeconds);
        axis.motor_torque = 0.0;
    }
}

std::vector<can::Frame> OdriveModel::takeOutbox() { return std::exchange(outbox_, {}); }

void OdriveModel::receive(const can::Frame& frame) {
    const auto& nodes = cfg_.can.nodes;
    const auto* node = std::find(nodes.begin(), nodes.end(), frame.id >> 5U);
    if (node == nodes.end()) {
        return;
    }
    Axis& axis = axes_.at(static_cast<std::size_t>(node - nodes.begin()));
    axis.watchdog = std::llround(cfg_.watchdog_timeout / kSeconds);  // Any frame feeds it.
    const auto command = static_cast<can::Command>(frame.id & 0x1FU);
    if (frame.remote) {
        if (command == can::Command::EncoderCount) {
            outbox_.push_back(can::encoderCount(
                *node, {static_cast<std::int32_t>(axis.shadow), inTurn(axis.shadow)}));
        } else if (command == can::Command::MotorCurrent) {
            const double current = axis.wanted_torque / cfg_.tuning.torque_constant;
            outbox_.push_back(can::motorCurrent(*node, current, current));
        } else if (command == can::Command::BusVoltage) {
            outbox_.push_back(can::busVoltage(*node, bus_ + bus_offset_, 0.0));
        }
        return;
    }
    switch (command) {
        case can::Command::Estop:
            axis.error |= kEstop;
            break;
        case can::Command::ClearErrors:
            axis.error = 0;
            axis.spi_error_rate = 0.0;
            break;
        case can::Command::SetControllerMode:
            axis.setpoint.mode = static_cast<ControlMode>(can::readNumber(frame, 0));
            break;
        case can::Command::SetAxisState:
            if (can::readNumber(frame, 0) == static_cast<std::uint32_t>(AxisState::ClosedLoop)) {
                if (axis.error == 0 && !axis.armed) {
                    axis.armed = true;
                    axis.law.reset();
                    axis.setpoint.position = axis.tracked;  // The firmware holds the pose first.
                }
            } else {
                axis.armed = false;
            }
            break;
        case can::Command::SetInputPosition:
            axis.setpoint.position = can::readFloat(frame, 0);
            axis.setpoint.velocity = can::readThousandths(frame, 4);
            axis.setpoint.torque = can::readThousandths(frame, 6);
            break;
        case can::Command::SetInputVelocity:
            axis.setpoint.velocity = can::readFloat(frame, 0);
            axis.setpoint.torque = can::readFloat(frame, 4);
            break;
        case can::Command::SetInputTorque:
            axis.setpoint.torque = can::readFloat(frame, 0);
            break;
        default:
            break;
    }
}

Vector<2> OdriveModel::tick(const Vector<2>& links, const Faults& faults) {
    ++ticks_;
    bus_offset_ = faults.bus_voltage_offset;
    if (faults.foreign_polling) {
        for (Axis& axis : axes_) {
            axis.watchdog = std::llround(cfg_.watchdog_timeout / kSeconds);
        }
    }
    // The button opens the relay in the supply of the drive, whatever the programs do.
    const bool cut = faults.estop_pressed;
    bus_ += ((cut ? 0.0 : kSupply) - bus_) * kSeconds / (cut ? kBusTimeConstant : kBusRise);

    Vector<2> torque;
    for (std::size_t i = 0; i < kMotors; ++i) {
        const auto k = static_cast<Eigen::Index>(i);
        axisTick(i, rawAngle(i, links(k), faults.axes.at(i)), faults);
        torque(k) = cfg_.tuning.gear_ratio * axes_.at(i).motor_torque;
    }
    publish(faults);
    return torque;
}

void OdriveModel::readEncoder(Axis& axis, double raw_angle, const AxisFaults& fault) {
    const bool good = !fault.encoder_open && !chance(fault.encoder_loss);
    axis.spi_error_rate += kSeconds * ((good ? 0.0 : 1.0) - axis.spi_error_rate);
    const bool strict = cfg_.can.firmware == Firmware::V0_5_1;
    if (axis.spi_error_rate > (strict ? 0.005 : 0.05)) {
        axis.error |= kEncoderFailed;
    }
    if (fault.encoder_frozen && !axis.was_frozen) {
        axis.frozen = raw_angle;
    }
    axis.was_frozen = fault.encoder_frozen;
    if (good) {
        double seen = raw_angle + fault.magnet_slip +
                      std::normal_distribution<>(0.0, cfg_.encoder_noise)(rng_);
        if (fault.encoder_frozen) {
            seen = axis.frozen;
        }
        if (fault.encoder_zero) {
            seen = 0.0;
        }
        axis.shadow += shortest(static_cast<std::int64_t>(std::floor(seen / kCount)) - axis.shadow);
    }
    // Same tracking loop as Encoder::update().
    axis.tracked += kSeconds * axis.speed;
    const double lag = static_cast<double>(axis.shadow) / kCountsPerTurn - axis.tracked;
    axis.tracked += kSeconds * kTrackerKp * lag;
    axis.speed += kSeconds * kTrackerKi * lag;
}

void OdriveModel::axisTick(std::size_t motor, double angle, const Faults& faults) {
    Axis& axis = axes_.at(motor);
    const AxisTuning& tuning = cfg_.tuning.axes.at(motor);
    if (axis.watchdog > 0) {
        --axis.watchdog;
    } else {
        axis.error |= kWatchdog;
    }
    const double volts = bus_ + bus_offset_;
    if (volts < cfg_.undervoltage || volts > cfg_.overvoltage) {
        axis.error |= kMotorFailed;
    }
    // Errors raised so far disarm now; encoder and controller errors below remove
    // their torque in the same cycle, as in the firmware.
    if (axis.error != 0) {
        axis.armed = false;
    }
    readEncoder(axis, angle, faults.axes.at(motor));
    if (std::abs(axis.speed) > tuning.speed_limit * cfg_.speed_tolerance) {
        axis.error |= kControllerFailed;
    }
    if (axis.error != 0) {
        axis.armed = false;
    }

    axis.motor_torque = axis.wanted_torque = 0.0;
    if (!axis.armed) {
        return;
    }
    axis.wanted_torque = axis.law.update(axis.setpoint, axis.tracked, axis.speed, tuning, kSeconds);
    // A wrong rotor angle turns torque current into field current, or reverses the torque.
    const double seen = static_cast<double>(axis.shadow) * kCount;
    axis.motor_torque = cfg_.can.mountings.at(motor).direction * axis.wanted_torque *
                        std::cos(cfg_.pole_pairs * (angle - seen));
}

void OdriveModel::publish(const Faults& faults) {
    const auto every = [this](hw::Micros period, hw::Micros offset = 0) {
        return static_cast<hw::Micros>(ticks_) * kStep % period == offset;
    };
    const bool cyclic = cfg_.can.firmware == Firmware::V0_5_6;
    for (std::size_t i = 0; i < kMotors; ++i) {
        const Axis& axis = axes_.at(i);
        const std::uint32_t node = cfg_.can.nodes.at(i);
        if (cyclic && every(2000)) {
            outbox_.push_back(can::encoderCount(
                node, {static_cast<std::int32_t>(axis.shadow), inTurn(axis.shadow)}));
        }
        if (cyclic && every(4000)) {
            const double current = axis.wanted_torque / cfg_.tuning.torque_constant;
            outbox_.push_back(can::motorCurrent(node, current, current));
        }
        if (every(10000) && !faults.heartbeat_cut) {
            outbox_.push_back(can::heartbeat(
                node, {axis.error, axis.armed ? AxisState::ClosedLoop : AxisState::Idle,
                       (axis.error & (kEncoderFailed | kControllerFailed)) != 0}));
        }
    }
    if (cyclic && every(10000, 5000)) {
        outbox_.push_back(can::busVoltage(cfg_.can.nodes[0], bus_ + bus_offset_, 0.0));
    }
}

}  // namespace pendulum::sim
