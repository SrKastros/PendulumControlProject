/// @file sim_rig.hpp
/// @brief Simulated arm, ODrive, CAN link and encoders with fault switches.
///
/// The drive model copies the ODrive fw-v0.5.6 behaviours that matter for safety:
/// the 8 kHz watchdog that any axis frame feeds, the filtered SPI error rate, commutation
/// from the last good encoder count, the kept torque input, the edge-triggered endstop
/// input and the torque-mode speed limiter.
#pragma once

#include <deque>
#include <random>

#include "pendulum/hw/interfaces.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::hw::sim {

/// Arm and motor values. The defaults are a fixed copy for the tests; plantFrom() reads a rig.
struct PlantConfig {
    double inertia = 0.00599;        ///< [kg m^2]
    double gravity_torque = 0.258;   ///< [N m] m*g*l
    double damping = 0.0005;         ///< [N m s/rad]
    double coulomb = 0.02;           ///< [N m]
    double torque_constant = 0.031;  ///< [N m/A]
    int pole_pairs = 7;
};

/// Simulated plant with the values of a rig file.
PlantConfig plantFrom(const Rig& rig);

/// ODrive settings used by the model, in ODrive units.
struct DriveConfig {
    double watchdog_timeout = 0.020;  ///< [s]
    double current_limit = 10.0;      ///< [A]
    double speed_limit = 4.0;         ///< [turn/s]
    double speed_tolerance = 1.2;
    double speed_gain = 0.25;         ///< [N m/(turn/s)]
    double endstop_debounce = 0.005;  ///< [s]
    double overvoltage = 25.68;       ///< [V]
    double undervoltage = 18.0;       ///< [V]
};

/// Switches a test can flip at any time.
struct Faults {
    bool motor_encoder_open = false;    ///< Data line open: reads 0xFFFF through the pull-up.
    bool motor_encoder_zero = false;    ///< Data line shorted to ground: reads a valid zero.
    bool motor_encoder_frozen = false;  ///< Valid frames, angle no longer changes.
    double motor_encoder_loss = 0.0;    ///< Chance that one sample is corrupted.
    double motor_magnet_slip = 0.0;     ///< [rad]
    double motor_magnet_drift = 0.0;    ///< [rad/s] slowly growing slip.
    bool arm_encoder_open = false;
    bool arm_encoder_frozen = false;
    bool arm_magnet_weak = false;
    bool to_drive_cut = false;     ///< Frames from the Pi do not arrive.
    bool from_drive_cut = false;   ///< Frames from the drive do not arrive.
    bool heartbeat_cut = false;    ///< Only the heartbeat frames are missing.
    double frame_loss = 0.0;       ///< Chance that one frame is lost.
    bool foreign_polling = false;  ///< Another program polls the drive on the bus.
    bool estop_pressed = false;
    bool estop_aux_to_drive = true;  ///< Auxiliary contact wired to the drive.
    bool supply_cut_by_estop = true;
    double bus_voltage_offset = 0.0;  ///< [V]
    double push = 0.0;                ///< External torque on the arm, such as a hand [N m].
};

/// @brief The complete simulated rig. Advance it with run().
class SimRig final : public MotorDrive, public ArmEncoder, public EstopContact {
  public:
    SimRig(const PlantConfig& plant, const DriveConfig& drive, double start_angle, unsigned seed);

    /// Advances plant, drive and bus by the given time in 125 us steps.
    void run(Micros duration);

    DriveFeedback feedback() override { return received_; }
    void send(DriveAction action, double torque) override;
    ArmSample read() override;
    bool closed() override { return !faults.estop_pressed; }

    /// Puts the arm at an angle, at rest, as a hand would. Does nothing while the motor is armed.
    void place(double angle);

    /// Restarts the drive processor, as a brown-out would.
    void rebootDrive();

    Micros now() const { return now_; }
    double angle() const { return angle_; }  ///< [rad] true arm angle, unwrapped.
    double speed() const { return speed_; }  ///< [rad/s]
    bool armed() const { return armed_; }
    double motorTorque() const { return motor_torque_; }  ///< [N m] real shaft torque.
    std::uint32_t driveError() const { return axis_error_; }
    double keptTorqueInput() const { return input_torque_; }

    Faults faults;

    static constexpr std::uint32_t kEncoderFailed = 0x100;
    static constexpr std::uint32_t kControllerFailed = 0x200;
    static constexpr std::uint32_t kMotorFailed = 0x40;
    static constexpr std::uint32_t kWatchdog = 0x800;
    static constexpr std::uint32_t kEndstop = 0x1000;
    static constexpr std::uint32_t kEstop = 0x4000;

  private:
    struct Command {
        Micros due;
        DriveAction action;
        double torque;
    };
    void tick();
    void driveTick();
    void publish();
    bool chance(double probability);

    PlantConfig plant_;
    DriveConfig cfg_;
    std::mt19937 rng_;
    std::deque<Command> to_drive_;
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
