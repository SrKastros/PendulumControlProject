/// @file sim_rig.hpp
/// @brief Simulated arm, ODrive, CAN link and encoders with fault switches.
///
/// The drive model copies the ODrive fw-v0.5.6 behaviours that matter for safety:
/// the 8 kHz watchdog that any axis frame feeds, the filtered SPI error rate, commutation
/// from the last good encoder count, the kept torque input, the edge-triggered endstop
/// input and the torque-mode speed limiter. Firmware::V0_5_1 copies how the older version
/// differs: feedback only on request, a stricter SPI error limit and a level-triggered endstop.
#pragma once

#include <deque>
#include <random>

#include "pendulum/hw/feedback_poller.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::hw::sim {

/// ReadyToSky 5010 360 KV motor and a small arm. The defaults are fixed for the tests;
/// plantFrom() reads a rig. None of these values has been measured.
struct PlantConfig {
    double inertia = 0.0014678;        ///< [kg m^2]
    double gravity_torque = 0.07236;   ///< [N m] m*g*l
    double damping = 0.00001;          ///< [N m s/rad]
    double coulomb = 0.008;            ///< [N m]
    double torque_constant = 0.02297;  ///< [N m/A]
    int pole_pairs = 7;                ///< Magnet pole pairs.
};

/// Simulated plant with the values of a rig file.
PlantConfig plantFrom(const Rig& rig);

/// ODrive settings used by the model, in ODrive units.
struct DriveConfig {
    Firmware firmware = Firmware::V0_5_6;  ///< Whose behaviour to copy.
    double watchdog_timeout = 0.020;       ///< [s]
    double current_limit = 5.0;            ///< [A]
    double speed_limit = 4.0;              ///< [turn/s]
    double speed_tolerance = 1.2;          ///< Overspeed error above this multiple of the limit.
    double speed_gain = 0.10;              ///< [N m/(turn/s)]
    double endstop_debounce = 0.005;       ///< [s]
    double overvoltage = 25.68;            ///< [V]
    double undervoltage = 18.0;            ///< [V]
};

/// Switches a test can flip at any time.
struct Faults {
    bool motor_encoder_open = false;    ///< Data line open: reads 0xFFFF through the pull-up.
    bool motor_encoder_zero = false;    ///< Data line shorted to ground: reads a valid zero.
    bool motor_encoder_frozen = false;  ///< Valid frames, angle no longer changes.
    double motor_encoder_loss = 0.0;    ///< Chance that one sample is corrupted.
    double motor_magnet_slip = 0.0;     ///< [rad]
    double motor_magnet_drift = 0.0;    ///< [rad/s] slowly growing slip.
    bool arm_encoder_open = false;      ///< Data line of the arm encoder open.
    bool arm_encoder_frozen = false;    ///< Arm encoder angle no longer changes.
    bool arm_magnet_weak = false;       ///< Arm encoder reports a weak magnet.
    bool to_drive_cut = false;          ///< Frames from the Pi do not arrive.
    bool from_drive_cut = false;        ///< Frames from the drive do not arrive.
    bool heartbeat_cut = false;         ///< Only the heartbeat frames are missing.
    bool stop_frames_lost = false;      ///< Only the emergency stop frames are lost.
    double frame_loss = 0.0;            ///< Chance that one frame is lost.
    bool foreign_polling = false;       ///< Another program polls the drive on the bus.
    bool estop_pressed = false;         ///< Stop button pressed.
    bool estop_aux_to_drive = true;     ///< Auxiliary contact wired to the drive.
    bool supply_cut_by_estop = true;    ///< The button also cuts the motor supply.
    double bus_voltage_offset = 0.0;    ///< [V]
    double push = 0.0;                  ///< External torque on the arm, such as a hand [N m].
};

/// @brief The complete simulated rig. Advance it with run().
class SimRig final : public MotorDrive, public ArmEncoder, public EstopContact {
  public:
    /// @param plant       Motor and arm.
    /// @param drive       Drive settings.
    /// @param start_angle [rad] arm angle at the start, zero hanging down.
    /// @param seed        Seed of the noise and of the random faults.
    SimRig(const PlantConfig& plant, const DriveConfig& drive, double start_angle, unsigned seed);

    /// Advances plant, drive and bus by the given time in 125 us steps.
    void run(Micros duration);

    DriveFeedback feedback() override { return received_; }
    void send(DriveAction action, double torque) override;
    /// Reads the simulated encoder on the arm.
    ArmSample read() override;
    bool closed() override { return !faults.estop_pressed; }

    /// Restarts the drive processor, as a brown-out would.
    void rebootDrive();

    Micros now() const { return now_; }                   ///< Simulated time.
    double angle() const { return angle_; }               ///< [rad] true arm angle, unwrapped.
    double speed() const { return speed_; }               ///< [rad/s]
    bool armed() const { return armed_; }                 ///< True while the motor carries current.
    double motorTorque() const { return motor_torque_; }  ///< [N m] real shaft torque.
    std::uint32_t driveError() const { return axis_error_; }  ///< Axis error bits.
    double keptTorqueInput() const { return input_torque_; }  ///< [N m] last command.

    Faults faults;  ///< Faults to inject now.

    bool held = false;        ///< Someone holds the arm and moves it at hand_speed.
    double hand_speed = 0.0;  ///< [rad/s]

    static constexpr std::uint32_t kEncoderFailed = 0x100;  ///< Axis error: encoder.
    static constexpr std::uint32_t kControllerFailed =
        0x200;  ///< Axis error: controller, such as overspeed.
    static constexpr std::uint32_t kMotorFailed = 0x40;  ///< Axis error: motor or supply.
    static constexpr std::uint32_t kWatchdog = 0x800;    ///< Axis error: no command in time.
    static constexpr std::uint32_t kEndstop = 0x1000;    ///< Axis error: stop input.
    static constexpr std::uint32_t kEstop = 0x4000;      ///< Axis error: stop frame received.

  private:
    enum class Frame : std::uint8_t { Action, AngleRequest, BusRequest };
    struct Command {
        Micros due;
        Frame frame;
        DriveAction action;
        double torque;
    };
    struct Reply {
        Micros due;
        Frame frame;
        double value;
    };
    void receive(const Command& command);
    void tick();
    void driveTick();
    void publish();
    bool chance(double probability);

    PlantConfig plant_;
    DriveConfig cfg_;
    std::mt19937 rng_;
    std::deque<Command> to_drive_;
    std::deque<Reply> from_drive_;
    FeedbackPoller poller_;
    DriveFeedback received_;

    Micros now_ = 0;
    double angle_;
    double speed_ = 0.0;
    double motor_torque_ = 0.0;
    double bus_ = 24.0;

    bool armed_ = false;
    std::uint32_t axis_error_ = 0;
    double input_torque_ = 0.0;
    std::int64_t watchdog_ = 0;
    double spi_error_rate_ = 0.0;
    double drive_angle_;        ///< [rad] last good count, used for commutation.
    double tracked_angle_;      ///< [rad]
    double drive_speed_ = 0.0;  ///< [rad/s]
    double frozen_motor_ = 0.0;
    bool was_frozen_motor_ = false;
    double frozen_arm_ = 0.0;
    bool was_frozen_arm_ = false;
    bool endstop_ = false;
    double endstop_time_ = 0.0;
};

}  // namespace pendulum::hw::sim
