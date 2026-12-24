#include "pendulum/hw/can_simple.hpp"

#include <algorithm>
#include <bit>
#include <cstddef>

namespace pendulum::hw::can {
namespace {

std::uint32_t read32(const Frame& frame, std::size_t offset) {
    std::uint32_t value = 0;
    for (std::size_t i = 4; i > 0; --i) {
        value = value << 8U | frame.data.at(offset + i - 1);
    }
    return value;
}

void write32(Frame& frame, std::uint32_t value) {
    for (std::size_t i = 0; i < 4; ++i) {
        frame.data.at(i) = static_cast<std::uint8_t>(value >> 8U * i & 0xFFU);
    }
    frame.size = 4;
}

}  // namespace

bool sentByDrive(std::uint32_t id) {
    // Heartbeat, error reports, estimates, count, current, sensorless, bus voltage, ADC voltage.
    constexpr std::array<std::uint32_t, 11> kReports = {0x01, 0x03, 0x04, 0x05, 0x09, 0x0A,
                                                        0x14, 0x15, 0x17, 0x1C, 0x1D};
    return std::find(kReports.begin(), kReports.end(), id & 0x1FU) != kReports.end();
}

std::optional<Heartbeat> parseHeartbeat(const Frame& frame) {
    if (frame.size < 8) {
        return std::nullopt;
    }
    Heartbeat result;
    result.axis_error = read32(frame, 0);
    result.state = static_cast<AxisState>(frame.data[4]);
    // Bit 0 of bytes 5 to 7: motor, encoder, controller. Bit 7 of byte 7 is "trajectory done".
    result.subsystem_error = ((frame.data[5] | frame.data[6] | frame.data[7]) & 1U) != 0;
    return result;
}

std::optional<std::int32_t> parseCountInTurn(const Frame& frame) {
    if (frame.size < 8) {
        return std::nullopt;
    }
    return static_cast<std::int32_t>(read32(frame, 4));
}

std::optional<double> parseBusVoltage(const Frame& frame) {
    if (frame.size < 4) {
        return std::nullopt;
    }
    return static_cast<double>(std::bit_cast<float>(read32(frame, 0)));
}

Frame setAxisState(std::uint32_t node, AxisState state) {
    Frame frame{frameId(node, Command::SetAxisState), 0, {}, false};
    write32(frame, static_cast<std::uint32_t>(state));
    return frame;
}

Frame setInputTorque(std::uint32_t node, double torque) {
    Frame frame{frameId(node, Command::SetInputTorque), 0, {}, false};
    write32(frame, std::bit_cast<std::uint32_t>(static_cast<float>(torque)));
    return frame;
}

Frame estop(std::uint32_t node) { return {frameId(node, Command::Estop), 0, {}, false}; }

Frame request(std::uint32_t node, Command report) { return {frameId(node, report), 0, {}, true}; }

Frame clearErrors(std::uint32_t node) {
    return {frameId(node, Command::ClearErrors), 0, {}, false};
}

}  // namespace pendulum::hw::can
