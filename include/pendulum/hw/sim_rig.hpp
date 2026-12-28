/// @file sim_rig.hpp
/// @brief Simulated double pendulum, both axes of the ODrive, CAN link and encoders with faults.
///
/// The drive model copies the ODrive fw-v0.5.6 behaviours that matter for safety:
/// the 8 kHz watchdog that any axis frame feeds, the filtered SPI error rate, commutation
/// from the last good encoder count, the kept torque input and the torque-mode speed limiter.
/// Firmware::V0_5_1 copies how the older version differs: feedback only on request and a stricter
/// SPI error limit. The belts are taken as stiff.
#pragma once

#include <array>
#include <deque>
#include <random>

#include "pendulum/double_pendulum.hpp"
#include "pendulum/hw/feedback_poller.hpp"
#include "pendulum/hw/interfaces.hpp"

namespace pendulum::hw::sim {

/// 5010 360 KV motor and its belt. No value has been measured.
struct MotorConfig {
    double torque_constant = 0.02297;  ///< [N m/A]
    int pole_pairs = 7;                ///< Magnet pole pairs.
    double gear_ratio = 3.75;          ///< Motor turns per turn of the link.
};

/// ODrive settings used by the model, in ODrive units.
struct DriveConfig {
    Firmware firmware = Firmware::V0_5_6;  ///< Whose behaviour to copy.
    double watchdog_timeout = 0.020;       ///< [s]
    double current_limit = 5.0;            ///< [A]
    double speed_limit = 10.0;             ///< [turn/s]
    double speed_tolerance = 1.2;          ///< Overspeed error above this multiple of the limit.
    double speed_gain = 0.10;              ///< [N m/(turn/s)]
    double overvoltage = 28.0;             ///< [V]
    double undervoltage = 18.0;            ///< [V]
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
    std::array<AxisFaults, kMotors> axes;  ///< Motor 1, motor 2.
    bool to_drive_cut = false;             ///< Frames from the Pi do not arrive.
    bool from_drive_cut = false;           ///< Frames from the drive do not arrive.
    bool heartbeat_cut = false;            ///< Only the heartbeat frames are missing.
    bool stop_frames_lost = false;         ///< Only the emergency stop frames are lost.
    double frame_loss = 0.0;               ///< Chance that one frame is lost.
    bool foreign_polling = false;          ///< Another program polls the drive on the bus.
    bool estop_pressed = false;            ///< Stop button pressed.
    bool estop_to_pi_cut = false;          ///< The Pi does not see the button.
    double bus_voltage_offset = 0.0;       ///< [V]
    Vector<2> push = Vector<2>::Zero();    ///< Outside torque on each link, such as a hand [N m].
};

/// @brief The complete simulated rig. Advance it with run().
class SimRig final : public MotorDrive, public EstopContact {
  public:
    /// @param pendulum Both links.
    /// @param drive    Drive settings, the same for both axes.
    /// @param start    Angles and speeds of both links at the start.
    /// @param seed     Seed of the noise and of the random faults.
    SimRig(const DoublePendulum& pendulum, const DriveConfig& drive, const Vector<4>& start,
           unsigned seed);

    /// Advances pendulum, drive and bus by the given time in 125 us steps.
    void run(Micros duration);

    DriveFeedback feedback() override { return received_; }
    void send(DriveAction action, const Vector<2>& torque) override;
    bool released() override { return !faults.estop_pressed || faults.estop_to_pi_cut; }

    /// Restarts the drive processor, as a brown-out would.
    void rebootDrive();

    Micros now() const { return now_; }                ///< Simulated time.
    const Vector<4>& state() const { return state_; }  ///< True angles and speeds.
    /// True while a motor carries current.
    bool armed() const { return axes_[0].armed || axes_[1].armed; }
    /// True shaft torque of a motor [N m].
    double motorTorque(std::size_t motor) const { return axes_.at(motor).motor_torque; }
    /// Error bits of an axis.
    std::uint32_t driveError(std::size_t motor) const { return axes_.at(motor).error; }
    /// Last torque command that an axis received [N m].
    double keptTorqueInput(std::size_t motor) const { return axes_.at(motor).input_torque; }

    Faults faults;  ///< Faults to inject now.

    bool held = false;                         ///< Someone turns both links by hand.
    Vector<2> hand_speed = Vector<2>::Zero();  ///< [rad/s] of each link while held.

    static constexpr std::uint32_t kEncoderFailed = 0x100;  ///< Axis error: encoder.
    static constexpr std::uint32_t kControllerFailed =
        0x200;  ///< Axis error: controller, such as overspeed.
    static constexpr std::uint32_t kMotorFailed = 0x40;  ///< Axis error: motor or supply.
    static constexpr std::uint32_t kWatchdog = 0x800;    ///< Axis error: no command in time.
    static constexpr std::uint32_t kEstop = 0x4000;      ///< Axis error: stop frame received.

  private:
    enum class Frame : std::uint8_t { Action, AngleRequest, BusRequest };
    struct Command {
        Micros due;
        std::size_t motor;
        Frame frame;
        DriveAction action;
        double torque;
    };
    struct Reply {
        Micros due;
        std::size_t motor;
        Frame frame;
        double value;
    };
    struct Axis {
        bool armed = false;
        std::uint32_t error = 0;
        double input_torque = 0.0;
        double motor_torque = 0.0;
        std::int64_t watchdog = 0;
        double spi_error_rate = 0.0;
        double seen_angle = 0.0;     ///< [rad] last good count, used for commutation.
        double tracked_angle = 0.0;  ///< [rad]
        double speed = 0.0;          ///< [rad/s]
        double frozen = 0.0;
        bool was_frozen = false;
    };
    void receive(const Command& command);
    void tick();
    void axisTick(std::size_t motor);
    void publish();
    bool chance(double probability);
    double motorAngle(std::size_t motor) const;

    DoublePendulum pendulum_;
    MotorConfig motor_;
    DriveConfig cfg_;
    std::mt19937 rng_;
    std::deque<Command> to_drive_;
    std::deque<Reply> from_drive_;
    FeedbackPoller poller_;
    DriveFeedback received_;

    Micros now_ = 0;
    Vector<4> state_;
    double bus_ = 24.0;
    std::array<Axis, kMotors> axes_;
};

}  // namespace pendulum::hw::sim
