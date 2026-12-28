#include "pendulum/hw/linux_drivers.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/gpio.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <system_error>

#include "pendulum/types.hpp"

namespace pendulum::hw {

FileDescriptor::~FileDescriptor() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

void throwErrno(const std::string& what) {
    throw std::system_error(errno, std::generic_category(), what);
}

Micros monotonicMicros() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

double countToAngle(int count, const EncoderMounting& mounting) {
    const double turns = static_cast<double>(count - mounting.zero_count) / kCountsPerTurn;
    return wrapAngle(mounting.direction * turns * 2.0 * kPi);
}

CanDrive::CanDrive(const CanDriveConfig& config)
    : config_(config), socket_(::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW)) {
    if (socket_.get() < 0) {
        throwErrno("cannot open a CAN socket");
    }
    // Standard frames of these two nodes only, both data and remote ones.
    std::array<can_filter, kMotors> filters{};
    for (std::size_t i = 0; i < kMotors; ++i) {
        filters.at(i).can_id = config.nodes.at(i) << 5U;
        filters.at(i).can_mask = CAN_EFF_FLAG | (CAN_SFF_MASK & ~0x1FU);
    }
    if (::setsockopt(socket_.get(), SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof filters) <
        0) {
        throwErrno("cannot set the CAN filter");
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(::if_nametoindex(config.interface.c_str()));
    if (address.can_ifindex == 0) {
        throwErrno("CAN interface " + config.interface);
    }
    if (::bind(socket_.get(), reinterpret_cast<const sockaddr*>(&address), sizeof address) < 0) {
        throwErrno("cannot use CAN interface " + config.interface);
    }
}

void CanDrive::apply(const can::Frame& frame, Micros now, const CanDriveConfig& config,
                     DriveFeedback& feedback) {
    const auto* node = std::find(config.nodes.begin(), config.nodes.end(), frame.id >> 5U);
    if (node == config.nodes.end()) {
        return;
    }
    const auto motor = static_cast<std::size_t>(node - config.nodes.begin());
    AxisFeedback& axis = feedback.axes.at(motor);
    switch (static_cast<can::Command>(frame.id & 0x1FU)) {
        case can::Command::Heartbeat:
            if (const auto heartbeat = can::parseHeartbeat(frame)) {
                axis.heartbeat_time = now;
                axis.axis_error = heartbeat->axis_error;
                axis.state = heartbeat->state;
                axis.subsystem_error = heartbeat->subsystem_error;
            }
            break;
        case can::Command::EncoderCount:
            if (const auto count = can::parseCountInTurn(frame)) {
                axis.angle_time = now;
                axis.motor_angle = countToAngle(*count, config.mountings.at(motor));
            }
            break;
        case can::Command::BusVoltage:
            if (const auto voltage = can::parseBusVoltage(frame)) {
                feedback.bus_time = now;
                feedback.bus_voltage = *voltage;
            }
            break;
        default:
            // Only this program may command the drive, and it does not receive its own frames.
            if (!can::sentByDrive(frame.id)) {
                feedback.foreign_sender = true;
            }
            break;
    }
}

DriveFeedback CanDrive::feedback() {
    // The bound keeps the time of one cycle limited even on a flooded bus.
    constexpr int kMostFrames = 64;
    for (int i = 0; i < kMostFrames; ++i) {
        can_frame raw{};
        if (::read(socket_.get(), &raw, sizeof raw) != static_cast<ssize_t>(sizeof raw)) {
            break;
        }
        if ((raw.can_id & CAN_RTR_FLAG) != 0) {
            feedback_.foreign_sender = true;  // A request also feeds the watchdog.
            continue;
        }
        can::Frame frame;
        frame.id = raw.can_id & CAN_SFF_MASK;
        frame.size = std::min<std::uint8_t>(raw.can_dlc, 8);
        std::copy_n(std::begin(raw.data), frame.size, frame.data.begin());
        apply(frame, monotonicMicros(), config_, feedback_);
        for (std::size_t motor = 0; motor < kMotors; ++motor) {
            if (frame.id == can::frameId(config_.nodes.at(motor), can::Command::EncoderCount)) {
                counts_.at(motor) = can::parseCountInTurn(frame);
            }
        }
    }
    return feedback_;
}

void CanDrive::send(DriveAction action, const Vector<2>& torque) {
    if (action == DriveAction::ClearErrors) {
        feedback_.foreign_sender = false;
    }
    for (std::size_t motor = 0; motor < kMotors; ++motor) {
        command(motor, action, torque(static_cast<Eigen::Index>(motor)));
    }
    if (config_.firmware == Firmware::V0_5_6) {
        return;  // This version sends its reports by itself.
    }
    const FeedbackRequests requests = poller_.next(action, monotonicMicros());
    if (requests.angle) {
        for (const std::uint32_t node : config_.nodes) {
            transmit(can::request(node, can::Command::EncoderCount));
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

void CanDrive::command(std::size_t motor, DriveAction action, double torque) {
    const std::uint32_t node = config_.nodes.at(motor);
    switch (action) {
        case DriveAction::Silent:
            return;
        case DriveAction::Estop:
            transmit(can::estop(node));
            return;
        case DriveAction::EnterClosedLoop:
            transmit(can::setAxisState(node, AxisState::ClosedLoop));
            torque = 0.0;
            break;
        case DriveAction::ClearErrors:
            transmit(can::clearErrors(node));
            torque = 0.0;
            break;
        case DriveAction::Torque:
            break;
    }
    transmit(can::setInputTorque(node, config_.mountings.at(motor).direction * torque));
}

void CanDrive::transmit(const can::Frame& frame) {
    can_frame raw{};
    raw.can_id = frame.id | (frame.remote ? CAN_RTR_FLAG : 0U);
    raw.can_dlc = frame.size;
    std::copy_n(frame.data.begin(), frame.size, std::begin(raw.data));
    // A lost frame is not repeated: the next cycle sends a newer one, and if all are lost the
    // drive's watchdog stops the motor.
    if (::write(socket_.get(), &raw, sizeof raw) != static_cast<ssize_t>(sizeof raw)) {
        ++send_failures_;
    }
}

GpioEstop::GpioEstop(const std::string& chip, unsigned line, bool normally_closed)
    : normally_closed_(normally_closed) {
    const FileDescriptor device(::open(chip.c_str(), O_RDONLY | O_CLOEXEC));
    if (device.get() < 0) {
        throwErrno("cannot open " + chip);
    }
    gpio_v2_line_request request{};
    request.offsets[0] = line;
    request.num_lines = 1;
    request.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
    std::strncpy(request.consumer, "pendulum-estop", sizeof request.consumer - 1);
    if (::ioctl(device.get(), GPIO_V2_GET_LINE_IOCTL, &request) < 0) {
        throwErrno("cannot use line " + std::to_string(line) + " of " + chip);
    }
    line_ = FileDescriptor(request.fd);
}

bool GpioEstop::released() {
    gpio_v2_line_values values{};
    values.mask = 1;
    if (::ioctl(line_.get(), GPIO_V2_LINE_GET_VALUES_IOCTL, &values) != 0) {
        return false;
    }
    const bool contact_closed = (values.bits & 1U) == 0;
    return contact_closed == normally_closed_;
}

}  // namespace pendulum::hw
