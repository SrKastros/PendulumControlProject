/**
 * @file can_bus.hpp
 * @brief Where CAN frames go: a real bus or a simulated one.
 */
#pragma once

#include <optional>

#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::hw::can {

/// A frame and the moment it arrived.
struct Received {
    Frame frame;      ///< The frame.
    Micros time = 0;  ///< Arrival, on the clock of Bus::now().
};

/**
 * @brief One end of a CAN bus.
 *
 * CanDrive writes the same frames to every implementation: the CAN board of the Raspberry Pi, the
 * simulated drive in this process and simulators in other processes.
 */
class Bus {
  public:
    virtual ~Bus() = default;
    /// Sends a frame without waiting. Returns false if it was not accepted.
    virtual bool write(const Frame& frame) = 0;
    /// Takes the oldest frame that has arrived, without waiting.
    virtual std::optional<Received> read() = 0;
    /// Present time.
    virtual Micros now() const = 0;
};

}  // namespace pendulum::hw::can
