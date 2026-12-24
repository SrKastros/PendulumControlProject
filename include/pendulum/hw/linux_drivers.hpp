/**
 * @file linux_drivers.hpp
 * @brief Drivers for the real rig on a Raspberry Pi: ODrive over CAN, stop button, elbow encoder.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "pendulum/hw/as5048a.hpp"
#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/feedback_poller.hpp"
#include "pendulum/hw/file_descriptor.hpp"
#include "pendulum/hw/interfaces.hpp"

namespace pendulum::hw {

/// Time of the monotonic clock [us].
Micros monotonicMicros();

/// How a magnetic encoder sits on its shaft.
struct EncoderMounting {
    int zero_count = 0;  ///< Raw count with both links hanging down.
    int direction = 1;   ///< +1 if the count rises counter-clockwise, otherwise -1.
};

/// Converts a raw AS5048A count to an angle from hanging down, wrapped to one turn [rad].
double countToAngle(int count, const EncoderMounting& mounting);

/// Settings of the ODrive connection.
struct CanDriveConfig {
    std::string interface = "can0";        ///< Linux network interface.
    std::uint32_t node = 0;                ///< CAN node of the axis.
    Firmware firmware = Firmware::V0_5_1;  ///< Firmware of the drive.
    EncoderMounting mounting;              ///< Encoder behind the motor.
};

/**
 * @brief ODrive 3.6 with firmware 0.5.1 or 0.5.6 on a CAN bus.
 *
 * Firmware 0.5.1 must be asked for the angle and the voltage. Every request also feeds the drive's
 * watchdog, so requests follow the rules of FeedbackPoller. A command to this node from anyone else
 * sets DriveFeedback::foreign_sender.
 */
class CanDrive final : public MotorDrive {
  public:
    /// @throws std::system_error if the interface cannot be opened.
    explicit CanDrive(const CanDriveConfig& config);

    DriveFeedback feedback() override;
    void send(DriveAction action, double torque) override;

    /// Asks once for the angle and the voltage without any command, for the monitor.
    void requestReports();

    /// Handles one received frame. Public so that tests need no CAN interface.
    static void apply(const can::Frame& frame, Micros now, const CanDriveConfig& config,
                      DriveFeedback& feedback);

    /// Latest raw encoder count; empty before the first one.
    std::optional<int> count() const { return count_; }

    /// Frames that the operating system did not accept.
    std::uint64_t sendFailures() const { return send_failures_; }

  private:
    void command(DriveAction action, double torque);
    void transmit(const can::Frame& frame);

    CanDriveConfig config_;
    FileDescriptor socket_;
    FeedbackPoller poller_;
    DriveFeedback feedback_;
    std::optional<int> count_;
    std::uint64_t send_failures_ = 0;
};

/**
 * @brief Stop button contact between a GPIO and ground, closed while released.
 *
 * The pull-up makes a broken wire read as pressed.
 */
class GpioEstop final : public EstopContact {
  public:
    /**
     * @param chip Device such as /dev/gpiochip0.
     * @param line Line number on that chip.
     * @throws std::system_error if the line cannot be used.
     */
    GpioEstop(const std::string& chip, unsigned line);

    bool closed() override;

  private:
    FileDescriptor line_;
};

/// AS5048A of the elbow, on an SPI bus of the Raspberry Pi.
class SpiElbowEncoder final : public ElbowEncoder {
  public:
    /// @throws std::system_error if the SPI device cannot be opened.
    SpiElbowEncoder(const std::string& device, const EncoderMounting& mounting);

    /// Reads the angle and the magnet state in one SPI message.
    ElbowSample read() override;

    /// Raw count of the last reading; empty if it failed.
    std::optional<int> count() const { return count_; }

  private:
    EncoderMounting mounting_;
    FileDescriptor device_;
    std::optional<int> count_;
};

}  // namespace pendulum::hw
