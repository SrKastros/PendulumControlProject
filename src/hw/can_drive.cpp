#include "pendulum/hw/can_drive.hpp"

#include <algorithm>

namespace pendulum::hw {
namespace {

constexpr double kTurn = 2.0 * kPi;

}  // namespace

double countToAngle(int count, const EncoderMounting& mounting) {
    const double turns = static_cast<double>(count - mounting.zero_count) / kCountsPerTurn;
    return wrapAngle(mounting.direction * turns * kTurn);
}

double positionToTurns(double position, const EncoderMounting& mounting) {
    return mounting.direction * position / kTurn +
           static_cast<double>(mounting.zero_count) / kCountsPerTurn;
}

CanDrive::CanDrive(can::Bus& bus, const CanDriveConfig& config) : bus_(bus), config_(config) {}

void CanDrive::apply(const can::Frame& frame, Micros time, const CanDriveConfig& config,
                     DriveFeedback& feedback) {
    const auto* node = std::find(config.nodes.begin(), config.nodes.end(), frame.id >> 5U);
    if (node == config.nodes.end()) {
        return;
    }
    if (frame.remote || !can::sentByDrive(frame.id)) {
        // Only this program may command the drive, and it does not receive its own frames. A
        // request counts too, because it feeds the watchdog.
        feedback.foreign_sender = true;
        return;
    }
    const auto motor = static_cast<std::size_t>(node - config.nodes.begin());
    AxisFeedback& axis = feedback.axes.at(motor);
    switch (static_cast<can::Command>(frame.id & 0x1FU)) {
        case can::Command::Heartbeat:
            if (const auto heartbeat = can::parseHeartbeat(frame)) {
                axis.heartbeat_time = time;
                axis.axis_error = heartbeat->axis_error;
                axis.state = heartbeat->state;
                axis.subsystem_error = heartbeat->subsystem_error;
            }
            break;
        case can::Command::EncoderCount:
            if (const auto count = can::parseEncoderCount(frame)) {
                const EncoderMounting& mounting = config.mountings.at(motor);
                axis.angle_time = time;
                axis.motor_angle = countToAngle(count->in_turn, mounting);
                axis.motor_position = mounting.direction * kTurn *
                                      (static_cast<double>(count->shadow) - mounting.zero_count) /
                                      kCountsPerTurn;
            }
            break;
        case can::Command::MotorCurrent:
            if (const auto current = can::parseMotorCurrent(frame)) {
                axis.current_time = time;
                axis.motor_current = config.mountings.at(motor).direction * *current;
            }
            break;
        case can::Command::BusVoltage:
            if (const auto voltage = can::parseBusVoltage(frame)) {
                feedback.bus_time = time;
                feedback.bus_voltage = *voltage;
            }
            break;
        default:
            break;
    }
}

DriveFeedback CanDrive::feedback() {
    // The bound keeps the time of one cycle limited even on a flooded bus.
    constexpr int kMostFrames = 64;
    for (int i = 0; i < kMostFrames; ++i) {
        const auto received = bus_.read();
        if (!received) {
            break;
        }
        const can::Frame& frame = received->frame;
        apply(frame, received->time, config_, feedback_);
        for (std::size_t motor = 0; motor < kMotors; ++motor) {
            if (!frame.remote &&
                frame.id == can::frameId(config_.nodes.at(motor), can::Command::EncoderCount)) {
                if (const auto count = can::parseEncoderCount(frame)) {
                    counts_.at(motor) = count->in_turn;
                }
            }
        }
    }
    return feedback_;
}

void CanDrive::send(const DriveCommand& command) {
    if (command.action == DriveAction::ClearErrors) {
        feedback_.foreign_sender = false;
    }
    for (std::size_t motor = 0; motor < kMotors; ++motor) {
        sendTo(motor, command);
    }
    if (config_.firmware == Firmware::V0_5_6) {
        return;  // This version sends its reports by itself.
    }
    const FeedbackRequests requests = poller_.next(command, bus_.now());
    if (requests.angle) {
        for (const std::uint32_t node : config_.nodes) {
            transmit(can::request(node, can::Command::EncoderCount));
        }
    }
    if (requests.current) {
        for (const std::uint32_t node : config_.nodes) {
            transmit(can::request(node, can::Command::MotorCurrent));
        }
    }
    if (requests.bus) {
        transmit(can::request(config_.nodes[0], can::Command::BusVoltage));
    }
}

void CanDrive::requestReports() {
    if (config_.firmware == Firmware::V0_5_1) {
        for (const std::uint32_t node : config_.nodes) {
            transmit(can::request(node, can::Command::EncoderCount));
        }
        transmit(can::request(config_.nodes[0], can::Command::BusVoltage));
    }
}

void CanDrive::sendTo(std::size_t motor, const DriveCommand& command) {
    const std::uint32_t node = config_.nodes.at(motor);
    switch (command.action) {
        case DriveAction::Silent:
            break;
        case DriveAction::Estop:
            transmit(can::estop(node));
            break;
        case DriveAction::ClearErrors:
            transmit(can::clearErrors(node));
            transmit(can::setInputTorque(node, 0.0));
            break;
        case DriveAction::EnterClosedLoop:
            // Mode and set points come first, so the axis never starts with old ones.
            transmit(can::setControllerMode(node, command.mode));
            sendSetpoints(motor, command);
            transmit(can::setAxisState(node, AxisState::ClosedLoop));
            break;
        case DriveAction::Run:
            sendSetpoints(motor, command);
            break;
    }
}

void CanDrive::sendSetpoints(std::size_t motor, const DriveCommand& command) {
    const std::uint32_t node = config_.nodes.at(motor);
    const EncoderMounting& mounting = config_.mountings.at(motor);
    const auto k = static_cast<Eigen::Index>(motor);
    const double torque = mounting.direction * command.torque(k);
    const double velocity = mounting.direction * command.velocity(k) / kTurn;
    switch (command.mode) {
        case ControlMode::Torque:
            transmit(can::setInputTorque(node, torque));
            break;
        case ControlMode::Velocity:
            transmit(can::setInputVelocity(node, velocity, torque));
            break;
        case ControlMode::Position:
            transmit(can::setInputPosition(node, positionToTurns(command.position(k), mounting),
                                           velocity, torque));
            break;
    }
}

void CanDrive::transmit(const can::Frame& frame) {
    // A lost frame is not repeated: the next cycle sends a newer one, and if all are lost the
    // drive's watchdog stops the motor.
    if (!bus_.write(frame)) {
        ++send_failures_;
    }
}

}  // namespace pendulum::hw
