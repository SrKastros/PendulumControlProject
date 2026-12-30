/**
 * @file odrive_model.hpp
 * @brief Simulated ODrive 3.6 with both motors and encoders. It speaks the real CAN messages.
 *
 * Every simulator uses this one model, so the controllers meet the same drive in the C++
 * simulation, MuJoCo, Gazebo and Isaac Lab. It copies the behaviours of firmware 0.5.6 that matter
 * for control and safety: the 8 kHz loop, the watchdog that any frame feeds, the filtered SPI error
 * rate, commutation from the last good count, set points that are kept, the cascaded control law
 * and its limits. Firmware::V0_5_1 copies how the older version differs: feedback only on request
 * and a stricter SPI error limit. It was written from the firmware source, not compared with a
 * real board.
 */
#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <vector>

#include "pendulum/drive_law.hpp"
#include "pendulum/hw/can_drive.hpp"
#include "pendulum/hw/can_simple.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::sim {

/// Settings of the simulated drive and motors.
struct OdriveConfig {
    hw::CanDriveConfig can{};         ///< Nodes, firmware and encoder mountings.
    DriveTuning tuning;               ///< Gains, limits and belt ratio.
    double watchdog_timeout = 0.020;  ///< [s]
    double speed_tolerance = 1.2;     ///< Overspeed error above this multiple of the limit.
    double overvoltage = 28.0;        ///< [V]
    double undervoltage = 18.0;       ///< [V]
    int pole_pairs = 7;               ///< Magnet pole pairs of the motors.
    double encoder_noise = 0.06 * kPi / 180.0;  ///< Noise of an AS5048A, RMS [rad].
};

/// Faults of one motor and its encoder.
struct AxisFaults {
    bool encoder_open = false;    ///< Data line open: reads 0xFFFF through the pull-up.
    bool encoder_zero = false;    ///< Data line shorted to ground: reads a valid zero.
    bool encoder_frozen = false;  ///< Valid frames, angle no longer changes.
    double encoder_loss = 0.0;    ///< Chance that one sample is corrupted.
    double magnet_slip = 0.0;     ///< [rad] of the motor.
    double belt_slip = 0.0;       ///< [rad] of the link: teeth skipped so far.
    bool blocked = false;         ///< Something holds the link.
};

/// Switches a test can flip at any time.
struct Faults {
    std::array<AxisFaults, hw::kMotors> axes;  ///< Motor 1, motor 2.
    bool to_drive_cut = false;                 ///< Frames from the Pi do not arrive.
    bool from_drive_cut = false;               ///< Frames from the drive do not arrive.
    bool heartbeat_cut = false;                ///< Only the heartbeat frames are missing.
    bool stop_frames_lost = false;             ///< Only the emergency stop frames are lost.
    double frame_loss = 0.0;                   ///< Chance that one frame is lost.
    bool foreign_polling = false;              ///< Another program polls the drive on the bus.
    bool estop_pressed = false;                ///< Stop button pressed.
    bool estop_to_pi_cut = false;              ///< The Pi does not see the button.
    double bus_voltage_offset = 0.0;           ///< [V]
    Vector<2> push = Vector<2>::Zero();        ///< Outside torque on each link [N m].
};

/// The drive. Call tick() once per period of its 8 kHz loop.
class OdriveModel {
  public:
    static constexpr hw::Micros kStep = 125;  ///< Period of the firmware's loop [us].

    /**
     * @param config Settings.
     * @param links  Angles of both links at the start [rad].
     * @param seed   Seed of the encoder noise and of the random faults.
     */
    OdriveModel(const OdriveConfig& config, const Vector<2>& links, unsigned seed);

    /// Handles a frame that arrived; answers go to the outbox.
    void receive(const hw::can::Frame& frame);

    /**
     * @brief Runs one period of the firmware's loop.
     * @param links  True angles of both links [rad].
     * @param faults Faults present now.
     * @return Torque of both drives at their links, without losses of the belts [N m].
     */
    Vector<2> tick(const Vector<2>& links, const Faults& faults);

    /// Frames sent since the last call, oldest first.
    std::vector<hw::can::Frame> takeOutbox();

    /// Restarts the processor, as a brown-out would.
    void reboot();

    /// True while a motor carries current.
    bool armed(std::size_t motor) const { return axes_.at(motor).armed; }
    /// True shaft torque of a motor [N m].
    double motorTorque(std::size_t motor) const { return axes_.at(motor).motor_torque; }
    /// Error bits of an axis.
    std::uint32_t error(std::size_t motor) const { return axes_.at(motor).error; }
    /// Set points that an axis keeps, in the units of the drive.
    const AxisSetpoint& setpoint(std::size_t motor) const { return axes_.at(motor).setpoint; }

    static constexpr std::uint32_t kMotorFailed = 0x40;     ///< Axis error: motor or supply.
    static constexpr std::uint32_t kEncoderFailed = 0x100;  ///< Axis error: encoder.
    static constexpr std::uint32_t kControllerFailed =
        0x200;  ///< Axis error: controller, such as overspeed.
    static constexpr std::uint32_t kWatchdog = 0x800;  ///< Axis error: no command in time.
    static constexpr std::uint32_t kEstop = 0x4000;    ///< Axis error: stop frame received.

  private:
    struct Axis {
        bool armed = false;
        std::uint32_t error = 0;
        AxisSetpoint setpoint;
        AxisLaw law;
        double wanted_torque = 0.0;  ///< Torque current times torque constant [N m].
        double motor_torque = 0.0;
        std::int64_t watchdog = 0;
        double spi_error_rate = 0.0;
        std::int64_t shadow = 0;  ///< Last good count with full turns, used for commutation.
        double tracked = 0.0;     ///< `pos_estimate` [turn]
        double speed = 0.0;       ///< `vel_estimate` [turn/s]
        double frozen = 0.0;
        bool was_frozen = false;
    };
    void axisTick(std::size_t motor, double angle, const Faults& faults);
    void readEncoder(Axis& axis, double raw_angle, const AxisFaults& fault);
    void publish(const Faults& faults);
    /// Angle of a motor as its encoder counts it, from the raw zero of the encoder [rad].
    double rawAngle(std::size_t motor, double link, const AxisFaults& fault) const;
    bool chance(double probability);

    OdriveConfig cfg_;
    std::mt19937 rng_;
    std::array<Axis, hw::kMotors> axes_;
    std::vector<hw::can::Frame> outbox_;
    std::uint64_t ticks_ = 0;
    double bus_ = 24.0;
    double bus_offset_ = 0.0;
};

}  // namespace pendulum::sim
