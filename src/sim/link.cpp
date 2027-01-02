#include "pendulum/sim/link.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <span>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>

namespace pendulum::sim {
namespace {

using hw::Micros;
namespace can = hw::can;

static_assert(std::endian::native == std::endian::little, "the link copies little-endian numbers");

constexpr std::array<std::uint8_t, 4> kMagic = {'P', 'D', 'L', '1'};
constexpr std::size_t kHeader = 16;
constexpr std::size_t kFrame = 16;
constexpr std::size_t kTruth = 40;  // Time and state.
constexpr std::size_t kMostFrames = 64;
constexpr std::size_t kMostBytes = 2048;
constexpr std::uint32_t kRemote = 1U << 31U;
constexpr Micros kLongestRequest = 100'000;

template <typename T>
void put(std::vector<std::uint8_t>& bytes, const T& value) {
    static_assert(std::is_arithmetic_v<T>);
    std::array<std::uint8_t, sizeof(T)> raw{};
    std::memcpy(raw.data(), &value, sizeof value);
    bytes.insert(bytes.end(), raw.begin(), raw.end());
}

template <typename T>
T get(std::span<const std::uint8_t> bytes, std::size_t offset) {
    static_assert(std::is_arithmetic_v<T>);
    T value{};
    std::memcpy(&value, bytes.subspan(offset, sizeof value).data(), sizeof value);
    return value;
}

void putHeader(std::vector<std::uint8_t>& bytes, std::size_t frames, bool flag,
               std::uint32_t sequence, std::uint32_t duration) {
    bytes.insert(bytes.end(), kMagic.begin(), kMagic.end());
    put(bytes, static_cast<std::uint8_t>(frames));
    put(bytes, static_cast<std::uint8_t>(flag ? 1 : 0));
    put(bytes, std::uint16_t{0});
    put(bytes, sequence);
    put(bytes, duration);
}

void putFrame(std::vector<std::uint8_t>& bytes, const can::Frame& frame) {
    put(bytes, frame.id | (frame.remote ? kRemote : 0U));
    put(bytes, static_cast<std::uint32_t>(frame.size));
    bytes.insert(bytes.end(), frame.data.begin(), frame.data.end());
}

can::Frame getFrame(std::span<const std::uint8_t> bytes, std::size_t offset) {
    can::Frame frame;
    const auto id = get<std::uint32_t>(bytes, offset);
    frame.id = id & ~kRemote;
    frame.remote = (id & kRemote) != 0;
    frame.size = bytes[offset + 4];  // Checked by complete().
    std::copy_n(bytes.begin() + static_cast<std::ptrdiff_t>(offset) + 8, 8, frame.data.begin());
    return frame;
}

/// True if a datagram has a header and as many frames as it says.
bool complete(std::span<const std::uint8_t> bytes, std::size_t fixed, std::size_t per_frame) {
    if (bytes.size() < fixed || !std::equal(kMagic.begin(), kMagic.end(), bytes.begin()) ||
        bytes[4] > kMostFrames || bytes.size() != fixed + bytes[4] * per_frame || bytes[5] > 1 ||
        bytes[6] != 0 || bytes[7] != 0) {
        return false;
    }
    for (std::size_t offset = fixed; offset < bytes.size(); offset += per_frame) {
        // One length byte and three reserved zero bytes.
        if (get<std::uint32_t>(bytes, offset + 4) > 8) {
            return false;
        }
    }
    return true;
}

bool validDuration(Micros duration) {
    return duration > 0 && duration <= kLongestRequest && duration % OdriveModel::kStep == 0;
}

sockaddr_in localAddress(std::uint16_t port) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return address;
}

hw::FileDescriptor openSocket() {
    hw::FileDescriptor result(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
    if (result.get() < 0) {
        hw::throwErrno("cannot open a UDP socket");
    }
    return result;
}

/// Waits until a datagram can be read.
bool readable(int socket, Micros timeout) {
    pollfd entry{socket, POLLIN, 0};
    const timespec wait{timeout / 1'000'000, timeout % 1'000'000 * 1000};
    return ::ppoll(&entry, 1, &wait, nullptr) > 0;
}

}  // namespace

LinkClient::LinkClient(std::uint16_t port) : socket_(openSocket()) {
    const sockaddr_in address = localAddress(port);
    if (::connect(socket_.get(), reinterpret_cast<const sockaddr*>(&address), sizeof address) < 0) {
        hw::throwErrno("cannot reach the simulator");
    }
}

bool LinkClient::write(const can::Frame& frame) {
    if (outgoing_.size() >= kMostFrames || frame.size > frame.data.size()) {
        return false;
    }
    outgoing_.push_back(frame);
    return true;
}

std::optional<can::Received> LinkClient::read() {
    if (incoming_.empty()) {
        return std::nullopt;
    }
    const can::Received result = incoming_.front();
    incoming_.pop_front();
    return result;
}

void LinkClient::exchange(Micros duration, bool restart) {
    if (!validDuration(duration)) {
        throw std::invalid_argument(
            "link duration must be a positive multiple of 125 us up to 100 ms");
    }
    constexpr int kTries = 40;
    constexpr Micros kWait = 50'000;  // [us]
    std::vector<std::uint8_t> request;
    putHeader(request, outgoing_.size(), restart, ++sequence_,
              static_cast<std::uint32_t>(duration));
    for (const can::Frame& frame : outgoing_) {
        putFrame(request, frame);
    }
    outgoing_.clear();
    std::array<std::uint8_t, kMostBytes> buffer{};
    for (int i = 0; i < kTries; ++i) {
        // Sending the same request again is harmless: the simulator repeats its answer.
        const auto begin = std::chrono::steady_clock::now();
        (void)::send(socket_.get(), request.data(), request.size(), 0);
        while (readable(socket_.get(), kWait)) {
            const ssize_t size = ::recv(socket_.get(), buffer.data(), buffer.size(), 0);
            const std::span<const std::uint8_t> answer(
                buffer.data(), static_cast<std::size_t>(std::max<ssize_t>(size, 0)));
            if (size <= 0) {
                // No simulator listens yet. Do not ask faster than usual.
                std::this_thread::sleep_until(begin + std::chrono::microseconds(kWait));
                break;
            }
            if (!complete(answer, kHeader + kTruth, kFrame + 8) ||
                get<std::uint32_t>(answer, 8) != sequence_) {
                continue;
            }
            Vector<4> state;
            for (Eigen::Index k = 0; k < 4; ++k) {
                state(k) = get<double>(answer, kHeader + 8 + 8 * static_cast<std::size_t>(k));
            }
            const Micros time = get<Micros>(answer, kHeader);
            if (!state.allFinite() || time < duration || time - duration != (restart ? 0 : now_)) {
                throw std::runtime_error("simulator returned invalid state or elapsed time");
            }
            if (restart) {
                incoming_.clear();
            }
            released_ = (answer[5] & 1U) != 0;
            now_ = time;
            truth_ = state;
            for (std::size_t k = 0; k < answer[4]; ++k) {
                const std::size_t offset = kHeader + kTruth + k * (kFrame + 8);
                incoming_.push_back(
                    {getFrame(answer, offset), get<std::int64_t>(answer, offset + kFrame)});
            }
            return;
        }
    }
    throw std::runtime_error("the simulator does not answer");
}

LinkServer::LinkServer(const OdriveConfig& config, std::uint16_t port)
    : config_(config),
      socket_(openSocket()),
      drive_(std::make_unique<OdriveModel>(config, Vector<2>::Zero(), 1)),
      bus_(std::make_unique<SimulatedBus>(*drive_, faults, 2)) {
    const sockaddr_in address = localAddress(port);
    if (::bind(socket_.get(), reinterpret_cast<const sockaddr*>(&address), sizeof address) < 0) {
        hw::throwErrno("cannot listen on UDP port " + std::to_string(port));
    }
}

LinkServer::~LinkServer() = default;

std::uint16_t LinkServer::port() const {
    sockaddr_in address{};
    socklen_t size = sizeof address;
    if (::getsockname(socket_.get(), reinterpret_cast<sockaddr*>(&address), &size) < 0) {
        hw::throwErrno("cannot read the port");
    }
    return ntohs(address.sin_port);
}

bool LinkServer::poll(Micros timeout) {
    if (asked_ || !readable(socket_.get(), timeout)) {
        return false;
    }
    std::array<std::uint8_t, kMostBytes> buffer{};
    sockaddr_in from{};
    socklen_t from_size = sizeof from;
    const ssize_t size = ::recvfrom(socket_.get(), buffer.data(), buffer.size(), 0,
                                    reinterpret_cast<sockaddr*>(&from), &from_size);
    if (size <= 0) {
        return false;
    }
    const std::span<const std::uint8_t> request(buffer.data(), static_cast<std::size_t>(size));
    if (!complete(request, kHeader, kFrame)) {
        return false;
    }
    std::vector<std::uint8_t> peer(sizeof from);
    std::memcpy(peer.data(), &from, sizeof from);
    const auto sequence = get<std::uint32_t>(request, 8);
    if (peer == peer_ && sequence == sequence_ && !last_answer_.empty()) {
        (void)::sendto(socket_.get(), last_answer_.data(), last_answer_.size(), 0,
                       reinterpret_cast<const sockaddr*>(&from), from_size);
        return false;
    }
    // Half-range comparison keeps a wrap from UINT32_MAX to 0 in order. In particular an
    // earlier restart arriving after a later step must not reset the simulated drive.
    if (peer == peer_ && sequence - sequence_ >= (1U << 31U)) {
        return false;
    }
    const bool restart = (request[5] & 1U) != 0;
    if (!peer_.empty() && peer != peer_ && !restart) {
        return false;
    }
    const Micros duration = get<std::uint32_t>(request, 12);
    if (!validDuration(duration)) {
        return false;
    }
    peer_ = std::move(peer);
    sequence_ = sequence;
    owed_ = duration;
    asked_ = true;
    if (restart) {
        restart_ = true;
        drive_ = std::make_unique<OdriveModel>(config_, Vector<2>::Zero(), 1);
        bus_ = std::make_unique<SimulatedBus>(*drive_, faults, 2);
    }
    for (std::size_t k = 0; k < request[4]; ++k) {
        bus_->write(getFrame(request, kHeader + k * kFrame));
    }
    return true;
}

bool LinkServer::takeRestart() { return std::exchange(restart_, false); }

Vector<2> LinkServer::tick(const Vector<4>& state, Micros step) {
    if (step <= 0 || step > owed_ || step % OdriveModel::kStep != 0 || !state.allFinite()) {
        throw std::invalid_argument("invalid physics step or non-finite simulator state");
    }
    const auto ticks = step / OdriveModel::kStep;
    Vector<2> sum = Vector<2>::Zero();
    for (Micros i = 0; i < ticks; ++i) {
        bus_->advance(OdriveModel::kStep);
        // Between two physics steps the links go on at their speed.
        const double ahead = 1e-6 * static_cast<double>(i * OdriveModel::kStep);
        sum += drive_->tick(state.head<2>() + ahead * state.tail<2>(), faults);
        bus_->collect();
    }
    owed_ -= ticks * OdriveModel::kStep;
    return sum / static_cast<double>(ticks) + faults.push;
}

void LinkServer::finish(const Vector<4>& state) {
    if (!state.allFinite()) {
        throw std::invalid_argument("non-finite simulator state after step");
    }
    if (asked_ && waiting()) {
        asked_ = false;
        answer(state);
    }
}

void LinkServer::answer(const Vector<4>& state) {
    std::vector<can::Received> frames;
    while (frames.size() < kMostFrames) {
        const auto received = bus_->read();
        if (!received) {
            break;
        }
        frames.push_back(*received);
    }
    std::vector<std::uint8_t> bytes;
    const bool released = !faults.estop_pressed || faults.estop_to_pi_cut;
    putHeader(bytes, frames.size(), released, sequence_, 0);
    put(bytes, static_cast<std::int64_t>(bus_->now()));
    for (const double value : state) {
        put(bytes, value);
    }
    for (const can::Received& frame : frames) {
        putFrame(bytes, frame.frame);
        put(bytes, static_cast<std::int64_t>(frame.time));
    }
    last_answer_ = std::move(bytes);
    (void)::sendto(socket_.get(), last_answer_.data(), last_answer_.size(), 0,
                   reinterpret_cast<const sockaddr*>(peer_.data()),
                   static_cast<socklen_t>(peer_.size()));
}

}  // namespace pendulum::sim
