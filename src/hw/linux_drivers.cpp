#include "pendulum/hw/linux_drivers.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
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
    const double turns = static_cast<double>(count - mounting.zero_count) / as5048a::kCountsPerTurn;
    return wrapAngle(mounting.direction * turns * 2.0 * kPi);
}

CanDrive::CanDrive(const CanDriveConfig& config)
    : config_(config), socket_(::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW)) {
    if (socket_.get() < 0) {
        throwErrno("cannot open a CAN socket");
    }
    // Standard frames of this node only, both data and remote ones.
    can_filter filter{};
    filter.can_id = config.node << 5U;
    filter.can_mask = CAN_EFF_FLAG | (CAN_SFF_MASK & ~0x1FU);
    if (::setsockopt(socket_.get(), SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof filter) < 0) {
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
    if (frame.id >> 5U != config.node) {
        return;
    }
    switch (static_cast<can::Command>(frame.id & 0x1FU)) {
        case can::Command::Heartbeat:
            if (const auto heartbeat = can::parseHeartbeat(frame)) {
                feedback.heartbeat_time = now;
                feedback.axis_error = heartbeat->axis_error;
                feedback.state = heartbeat->state;
                feedback.subsystem_error = heartbeat->subsystem_error;
            }
            break;
        case can::Command::EncoderCount:
            if (const auto count = can::parseCountInTurn(frame)) {
                feedback.angle_time = now;
                feedback.motor_angle = countToAngle(*count, config.mounting);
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
        if (frame.id == can::frameId(config_.node, can::Command::EncoderCount)) {
            count_ = can::parseCountInTurn(frame);
        }
    }
    return feedback_;
}

void CanDrive::send(DriveAction action, double torque) {
    command(action, torque);
    if (config_.firmware == Firmware::V0_5_6) {
        return;  // This version sends its reports by itself.
    }
    const FeedbackRequests requests = poller_.next(action, monotonicMicros());
    if (requests.angle) {
        transmit(can::request(config_.node, can::Command::EncoderCount));
    }
    if (requests.bus) {
        transmit(can::request(config_.node, can::Command::BusVoltage));
    }
}

void CanDrive::requestReports() {
    if (config_.firmware == Firmware::V0_5_1) {
        transmit(can::request(config_.node, can::Command::EncoderCount));
        transmit(can::request(config_.node, can::Command::BusVoltage));
    }
}

void CanDrive::command(DriveAction action, double torque) {
    const std::uint32_t node = config_.node;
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
            feedback_.foreign_sender = false;
            transmit(can::clearErrors(node));
            torque = 0.0;
            break;
        case DriveAction::Torque:
            break;
    }
    transmit(can::setInputTorque(node, config_.mounting.direction * torque));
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

GpioEstop::GpioEstop(const std::string& chip, unsigned line) {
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

bool GpioEstop::closed() {
    gpio_v2_line_values values{};
    values.mask = 1;
    return ::ioctl(line_.get(), GPIO_V2_LINE_GET_VALUES_IOCTL, &values) == 0 &&
           (values.bits & 1U) == 0;
}

SpiElbowEncoder::SpiElbowEncoder(const std::string& device, const EncoderMounting& mounting)
    : mounting_(mounting), device_(::open(device.c_str(), O_RDWR | O_CLOEXEC)) {
    if (device_.get() < 0) {
        throwErrno("cannot open " + device);
    }
    const std::uint8_t mode = SPI_MODE_1;
    const std::uint8_t bits = 8;
    const std::uint32_t speed = 500'000;  // Slow, because the cable is long and moves.
    if (::ioctl(device_.get(), SPI_IOC_WR_MODE, &mode) < 0 ||
        ::ioctl(device_.get(), SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ::ioctl(device_.get(), SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        throwErrno("cannot set up " + device);
    }
}

ElbowSample SpiElbowEncoder::read() {
    count_.reset();
    // Each reply comes with the next word: clear old errors, then angle, then diagnostics.
    constexpr std::array<std::uint16_t, 4> kCommands = {
        as5048a::readCommand(as5048a::kClearError), as5048a::readCommand(as5048a::kAngle),
        as5048a::readCommand(as5048a::kDiagnostics), as5048a::readCommand(as5048a::kNop)};
    std::array<std::array<std::uint8_t, 2>, kCommands.size()> sent{};
    std::array<std::array<std::uint8_t, 2>, kCommands.size()> received{};
    std::array<spi_ioc_transfer, kCommands.size()> transfers{};
    for (std::size_t i = 0; i < kCommands.size(); ++i) {
        sent[i] = {static_cast<std::uint8_t>(kCommands[i] >> 8U),
                   static_cast<std::uint8_t>(kCommands[i] & 0xFFU)};
        transfers[i].tx_buf = reinterpret_cast<std::uintptr_t>(sent[i].data());
        transfers[i].rx_buf = reinterpret_cast<std::uintptr_t>(received[i].data());
        transfers[i].len = 2;
        // Chip select must go high between words.
        transfers[i].cs_change = i + 1 < kCommands.size() ? 1 : 0;
    }
    if (::ioctl(device_.get(), SPI_IOC_MESSAGE(4), transfers.data()) < 0) {
        return {};
    }
    const auto reply = [&received](std::size_t i) {
        return as5048a::decodeReply(
            static_cast<std::uint16_t>(received[i][0] << 8U | received[i][1]));
    };
    const auto angle = reply(2);
    const auto diagnostics = reply(3);
    if (!angle || !diagnostics) {
        return {};
    }
    count_ = *angle;
    return {true, as5048a::magnetGood(*diagnostics), countToAngle(*angle, mounting_)};
}

}  // namespace pendulum::hw
