/**
 * @file linux_drivers.hpp
 * @brief Drivers for the real rig on a Raspberry Pi: both axes of the ODrive over CAN, stop button.
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/feedback_poller.hpp"
#include "pendulum/hw/file_descriptor.hpp"
#include "pendulum/hw/interfaces.hpp"

namespace pendulum::hw {

/// Time of the monotonic clock [us].
Micros monotonicMicros();

/// How a magnetic encoder sits on its shaft.
struct EncoderMounting {
    int zero_count = 0;  ///< Raw count with the link hanging down.
    int direction = 1;   ///< +1 if the count rises while the link turns counter-clockwise, else -1.
};

/// Counts per turn of an AS5048A.
inline constexpr int kCountsPerTurn = 16384;

/// Converts a raw AS5048A count to a motor angle from hanging down, wrapped to one turn [rad].
double countToAngle(int count, const EncoderMounting& mounting);

/// Settings of the ODrive connection.
struct CanDriveConfig {
    std::string interface = "can0";                     ///< Linux network interface.
    std::array<std::uint32_t, kMotors> nodes = {0, 1};  ///< CAN nodes of both axes.
    Firmware firmware = Firmware::V0_5_1;               ///< Firmware of the drive.
    std::array<EncoderMounting, kMotors> mountings;     ///< Encoder behind each motor.
};

/**
 * @brief Both axes of an ODrive 3.6 with firmware 0.5.1 or 0.5.6 on a CAN bus.
 *
 * Firmware 0.5.1 must be asked for the angles and the voltage. Every request also feeds the drive's
 * watchdog, so requests follow the rules of FeedbackPoller. A command to these nodes from anyone
 * else sets DriveFeedback::foreign_sender.
 */
class CanDrive final : public MotorDrive {
  public:
    /// @throws std::system_error if the interface cannot be opened.
    explicit CanDrive(const CanDriveConfig& config);

    DriveFeedback feedback() override;
    void send(DriveAction action, const Vector<2>& torque) override;

    /// Asks once for the angles and the voltage without any command, for the monitor.
    void requestReports();

    /// Handles one received frame. Public so that tests need no CAN interface.
    static void apply(const can::Frame& frame, Micros now, const CanDriveConfig& config,
                      DriveFeedback& feedback);

    /// Latest raw encoder count of a motor; empty before the first one.
    std::optional<int> count(std::size_t motor) const { return counts_.at(motor); }

    /// Frames that the operating system did not accept.
    std::uint64_t sendFailures() const { return send_failures_; }

  private:
    void command(std::size_t motor, DriveAction action, double torque);
    void transmit(const can::Frame& frame);

    CanDriveConfig config_;
    FileDescriptor socket_;
    FeedbackPoller poller_;
    DriveFeedback feedback_;
    std::array<std::optional<int>, kMotors> counts_;
    std::uint64_t send_failures_ = 0;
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
