/**
 * @file can_drive.hpp
 * @brief Driver of both axes of the ODrive, over any CAN bus.
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "pendulum/hw/can_bus.hpp"
#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/feedback_poller.hpp"
#include "pendulum/hw/interfaces.hpp"

namespace pendulum::hw {

/// How a magnetic encoder sits on its shaft.
struct EncoderMounting {
    int zero_count = 0;  ///< Raw count with the link hanging down.
    int direction = 1;   ///< +1 if the count rises while the link turns counter-clockwise, else -1.
};

/// Counts per turn of an AS5048A.
inline constexpr int kCountsPerTurn = 16384;

/// Converts a raw AS5048A count to a motor angle from hanging down, wrapped to one turn [rad].
double countToAngle(int count, const EncoderMounting& mounting);

/// Converts a motor position from hanging down [rad] to the position input of the drive [turn].
double positionToTurns(double position, const EncoderMounting& mounting);

/// Settings of the ODrive connection.
struct CanDriveConfig {
    std::string interface = "can0";                     ///< Linux network interface.
    std::array<std::uint32_t, kMotors> nodes = {0, 1};  ///< CAN nodes of both axes.
    Firmware firmware = Firmware::V0_5_1;               ///< Firmware of the drive.
    std::array<EncoderMounting, kMotors> mountings;     ///< Encoder behind each motor.
};

/**
 * @brief Both axes of an ODrive 3.6 or XDrive 3.6 with firmware 0.5.1 or 0.5.6 on a CAN bus.
 *
 * Firmware 0.5.1 must be asked for the angles and the voltage. Every request also feeds the drive's
 * watchdog, so requests follow the rules of FeedbackPoller. A command to these nodes from anyone
 * else sets DriveFeedback::foreign_sender.
 *
 * | DriveCommand | Messages to each axis |
 * | --- | --- |
 * | DriveAction::Run, torque | `0x00E` Set Input Torque |
 * | DriveAction::Run, velocity | `0x00D` Set Input Vel |
 * | DriveAction::Run, position | `0x00C` Set Input Pos |
 * | DriveAction::EnterClosedLoop | `0x00B` Set Controller Mode, set points, `0x007` Set State |
 * | DriveAction::ClearErrors | `0x018` Clear Errors, `0x00E` with zero |
 * | DriveAction::Estop | `0x002` Estop |
 * | DriveAction::Silent | none |
 *
 * A run in velocity or position mode also asks for the motor current, `0x014` Get Iq.
 */
class CanDrive final : public MotorDrive {
  public:
    /**
     * @param bus    Bus with the drive; must outlive this object.
     * @param config Nodes, firmware and encoders.
     */
    CanDrive(can::Bus& bus, const CanDriveConfig& config);

    DriveFeedback feedback() override;
    void send(const DriveCommand& command) override;

    /// Asks once for the angles and the voltage without any command, for the monitor.
    void requestReports();

    /// Handles one received frame. Public so that tests need no bus.
    static void apply(const can::Frame& frame, Micros time, const CanDriveConfig& config,
                      DriveFeedback& feedback);

    /// Latest raw encoder count of a motor; empty before the first one.
    std::optional<int> count(std::size_t motor) const { return counts_.at(motor); }

    /// Frames that the bus did not accept.
    std::uint64_t sendFailures() const { return send_failures_; }

  private:
    void sendTo(std::size_t motor, const DriveCommand& command);
    void sendSetpoints(std::size_t motor, const DriveCommand& command);
    void transmit(const can::Frame& frame);

    can::Bus& bus_;
    CanDriveConfig config_;
    FeedbackPoller poller_;
    DriveFeedback feedback_;
    std::array<std::optional<int>, kMotors> counts_;
    std::uint64_t send_failures_ = 0;
};

}  // namespace pendulum::hw
