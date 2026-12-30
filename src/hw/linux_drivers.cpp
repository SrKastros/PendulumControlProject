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
#include <ctime>
#include <system_error>

namespace pendulum::hw {

namespace {

/**
 * Moves the kernel's arrival time of a frame to the monotonic clock. A frame waits up to one
 * control period before it is read; without this the control loop would take old angles for new
 * ones.
 */
Micros arrival(msghdr& message) {
    constexpr Micros kOldest = 1'000'000;  // Older than this, the system clock was changed.
    const Micros now = monotonicMicros();
    for (cmsghdr* part = CMSG_FIRSTHDR(&message); part != nullptr;
         part = CMSG_NXTHDR(&message, part)) {
        if (part->cmsg_level != SOL_SOCKET || part->cmsg_type != SCM_TIMESTAMPNS) {
            continue;
        }
        timespec stamp{};
        timespec system{};
        std::memcpy(&stamp, CMSG_DATA(part), sizeof stamp);
        ::clock_gettime(CLOCK_REALTIME, &system);
        const Micros age = static_cast<Micros>(system.tv_sec - stamp.tv_sec) * 1'000'000 +
                           (system.tv_nsec - stamp.tv_nsec) / 1000;
        return age >= 0 && age < kOldest ? now - age : now;
    }
    return now;
}

}  // namespace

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

SocketCanBus::SocketCanBus(const CanDriveConfig& config)
    : socket_(::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW)) {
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
    const int on = 1;
    if (::setsockopt(socket_.get(), SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof on) < 0) {
        throwErrno("cannot ask for arrival times");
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

std::optional<can::Received> SocketCanBus::read() {
    can_frame raw{};
    iovec part{&raw, sizeof raw};
    alignas(cmsghdr) std::array<char, 64> control{};
    msghdr message{};
    message.msg_iov = &part;
    message.msg_iovlen = 1;
    message.msg_control = control.data();
    message.msg_controllen = control.size();
    if (::recvmsg(socket_.get(), &message, 0) != static_cast<ssize_t>(sizeof raw)) {
        return std::nullopt;
    }
    can::Received result;
    result.time = arrival(message);
    result.frame.id = raw.can_id & CAN_SFF_MASK;
    result.frame.remote = (raw.can_id & CAN_RTR_FLAG) != 0;
    result.frame.size = std::min<std::uint8_t>(raw.can_dlc, 8);
    std::copy_n(std::begin(raw.data), result.frame.size, result.frame.data.begin());
    return result;
}

bool SocketCanBus::write(const can::Frame& frame) {
    can_frame raw{};
    raw.can_id = frame.id | (frame.remote ? CAN_RTR_FLAG : 0U);
    raw.can_dlc = frame.size;
    std::copy_n(frame.data.begin(), frame.size, std::begin(raw.data));
    return ::write(socket_.get(), &raw, sizeof raw) == static_cast<ssize_t>(sizeof raw);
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
