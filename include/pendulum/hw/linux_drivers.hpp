/**
 * @file linux_drivers.hpp
 * @brief Devices of the Raspberry Pi: CAN interface, stop button and clock.
 */
#pragma once

#include <optional>
#include <string>

#include "pendulum/hw/can_bus.hpp"
#include "pendulum/hw/can_drive.hpp"
#include "pendulum/hw/file_descriptor.hpp"
#include "pendulum/hw/interfaces.hpp"

namespace pendulum::hw {

/// Time of the monotonic clock [us].
Micros monotonicMicros();

/// CAN interface of Linux (SocketCAN), with the arrival times that the kernel recorded.
class SocketCanBus final : public can::Bus {
  public:
    /**
     * @param config Interface and the two nodes to listen to.
     * @throws std::system_error if the interface cannot be opened.
     */
    explicit SocketCanBus(const CanDriveConfig& config);

    bool write(const can::Frame& frame) override;
    std::optional<can::Received> read() override;
    Micros now() const override { return monotonicMicros(); }

  private:
    FileDescriptor socket_;
};

/**
 * @brief Second contact of the stop button, between a GPIO and ground.
 *
 * The button of the parts list has one contact of each kind. The normally closed one cuts the
 * motor supply by itself, so only the normally open one is left for the Raspberry Pi. A broken wire
 * there reads as released. The program then still stops, because the drive loses its supply.
 */
class GpioEstop final : public EstopContact {
  public:
    /**
     * @param chip            Device such as /dev/gpiochip0.
     * @param line            Line number on that chip.
     * @param normally_closed True for a contact that opens when the button is pressed.
     * @throws std::system_error if the line cannot be used.
     */
    GpioEstop(const std::string& chip, unsigned line, bool normally_closed);

    bool released() override;

  private:
    FileDescriptor line_;
    bool normally_closed_;
};

}  // namespace pendulum::hw
