#include "pendulum/hw/can_simple.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>

namespace pendulum::hw::can {
namespace {

void write16(Frame& frame, std::size_t offset, std::uint16_t value) {
    frame.data.at(offset) = static_cast<std::uint8_t>(value & 0xFFU);
    frame.data.at(offset + 1) = static_cast<std::uint8_t>(value >> 8U);
    frame.size = static_cast<std::uint8_t>(std::max<std::size_t>(frame.size, offset + 2));
}

void write32(Frame& frame, std::size_t offset, std::uint32_t value) {
    write16(frame, offset, static_cast<std::uint16_t>(value & 0xFFFFU));
    write16(frame, offset + 2, static_cast<std::uint16_t>(value >> 16U));
}

void writeFloat(Frame& frame, std::size_t offset, double value) {
    write32(frame, offset, std::bit_cast<std::uint32_t>(static_cast<float>(value)));
}

void writeThousandths(Frame& frame, std::size_t offset, double value) {
    // A value that is not a number becomes zero: converting it would be undefined.
    const double scaled =
        std::isfinite(value) ? std::clamp(1000.0 * value, -32767.0, 32767.0) : 0.0;
    write16(frame, offset,
            static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(scaled))));
}

Frame command(std::uint32_t node, Command number) { return {frameId(node, number), 0, {}, false}; }

}  // namespace

std::uint32_t readNumber(const Frame& frame, std::size_t offset) {
    std::uint32_t value = 0;
    for (std::size_t i = 4; i > 0; --i) {
        value = value << 8U | frame.data.at(offset + i - 1);
    }
    return value;
}

double readFloat(const Frame& frame, std::size_t offset) {
    return static_cast<double>(std::bit_cast<float>(readNumber(frame, offset)));
}

double readThousandths(const Frame& frame, std::size_t offset) {
    const auto low = static_cast<std::uint32_t>(frame.data.at(offset));
    const auto high = static_cast<std::uint32_t>(frame.data.at(offset + 1));
    return 0.001 * static_cast<std::int16_t>(static_cast<std::uint16_t>(high << 8U | low));
}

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
    result.axis_error = readNumber(frame, 0);
    result.state = static_cast<AxisState>(frame.data[4]);
    // Bit 0 of bytes 5 to 7: motor, encoder, controller. Bit 7 of byte 7 is "trajectory done".
    result.subsystem_error = ((frame.data[5] | frame.data[6] | frame.data[7]) & 1U) != 0;
    return result;
}

std::optional<EncoderCount> parseEncoderCount(const Frame& frame) {
    if (frame.size < 8) {
        return std::nullopt;
    }
    return EncoderCount{static_cast<std::int32_t>(readNumber(frame, 0)),
                        static_cast<std::int32_t>(readNumber(frame, 4))};
}

std::optional<double> parseBusVoltage(const Frame& frame) {
    if (frame.size < 4) {
        return std::nullopt;
    }
    return readFloat(frame, 0);
}

std::optional<double> parseMotorCurrent(const Frame& frame) {
    if (frame.size < 8) {
        return std::nullopt;
    }
    return readFloat(frame, 4);
}

Frame setAxisState(std::uint32_t node, AxisState state) {
    Frame frame = command(node, Command::SetAxisState);
    write32(frame, 0, static_cast<std::uint32_t>(state));
    return frame;
}

Frame setControllerMode(std::uint32_t node, ControlMode mode) {
    constexpr std::uint32_t kPassthrough = 1;
    Frame frame = command(node, Command::SetControllerMode);
    write32(frame, 0, static_cast<std::uint32_t>(mode));
    write32(frame, 4, kPassthrough);
    return frame;
}

Frame setInputTorque(std::uint32_t node, double torque) {
    Frame frame = command(node, Command::SetInputTorque);
    writeFloat(frame, 0, torque);
    return frame;
}

Frame setInputVelocity(std::uint32_t node, double velocity, double torque) {
    Frame frame = command(node, Command::SetInputVelocity);
    writeFloat(frame, 0, velocity);
    writeFloat(frame, 4, torque);
    return frame;
}

Frame setInputPosition(std::uint32_t node, double position, double velocity, double torque) {
    Frame frame = command(node, Command::SetInputPosition);
    writeFloat(frame, 0, position);
    writeThousandths(frame, 4, velocity);
    writeThousandths(frame, 6, torque);
    return frame;
}

Frame estop(std::uint32_t node) { return command(node, Command::Estop); }

Frame request(std::uint32_t node, Command report) { return {frameId(node, report), 0, {}, true}; }

Frame clearErrors(std::uint32_t node) { return command(node, Command::ClearErrors); }

Frame heartbeat(std::uint32_t node, const Heartbeat& content) {
    Frame frame = command(node, Command::Heartbeat);
    write32(frame, 0, content.axis_error);
    frame.data[4] = static_cast<std::uint8_t>(content.state);
    frame.data[7] = content.subsystem_error ? 1 : 0;
    frame.size = 8;
    return frame;
}

Frame encoderCount(std::uint32_t node, const EncoderCount& count) {
    Frame frame = command(node, Command::EncoderCount);
    write32(frame, 0, static_cast<std::uint32_t>(count.shadow));
    write32(frame, 4, static_cast<std::uint32_t>(count.in_turn));
    return frame;
}

Frame motorCurrent(std::uint32_t node, double wanted, double measured) {
    Frame frame = command(node, Command::MotorCurrent);
    writeFloat(frame, 0, wanted);
    writeFloat(frame, 4, measured);
    return frame;
}

Frame busVoltage(std::uint32_t node, double voltage, double current) {
    Frame frame = command(node, Command::BusVoltage);
    writeFloat(frame, 0, voltage);
    writeFloat(frame, 4, current);
    return frame;
}

}  // namespace pendulum::hw::can
