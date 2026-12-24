/// @file safety_supervisor.hpp
/// @brief Decides every cycle whether the motor may produce torque.
#pragma once

#include <cstdint>

#include "pendulum/hw/rest_check.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// @brief Limits. The defaults suit a ReadyToSky 5010 360 KV motor on 24 V (assumed values).
struct SafetyConfig {
    /// True if the Pi reads a second encoder on the arm. False uses the motor encoder alone,
    /// and then a slipped magnet or coupling cannot be detected.
    bool has_arm_encoder = false;
    Micros period = 2000;              ///< Control period.
    Micros max_period = 6000;          ///< Longest accepted gap between cycles.
    Micros heartbeat_timeout = 35000;  ///< Three missed 10 ms heartbeats.
    Micros angle_timeout = 10000;      ///< Five missed 2 ms angle frames.
    Micros bus_timeout = 50000;        ///< Five missed 10 ms bus frames.
    Micros arm_timeout = 200000;       ///< Longest wait for closed loop.
    Micros recover_timeout = 100000;   ///< Longest wait for errors to clear.
    int bad_samples = 3;               ///< Consecutive bad cycles before a sensor fault.
    int frozen_samples = 10;           ///< Identical readings that mean a frozen encoder.
    int estop_repeats = 3;             ///< Emergency stop frames sent before going silent.
    int zero_torque_cycles = 5;        ///< Zero torque cycles sent before arming.
    double max_disagreement = 0.0873;  ///< [rad] between both encoders (5 degrees).
    double angle_min = 0.0;            ///< [rad] unwrapped arm angle.
    double angle_max = 0.0;            ///< [rad]
    double speed_limit = 22.0;         ///< [rad/s]
    double arming_speed = 1.0;         ///< [rad/s] highest speed at which arming is allowed.
    double torque_limit = 0.10;        ///< [N m]
    double torque_rate = 10.0;         ///< [N m/s]
    double bus_min = 20.0;             ///< [V]
    double bus_max = 25.5;             ///< [V]
    double speed_filter = 0.010;       ///< [s] time constant of the speed estimate.
    double rest_tolerance = 0.14;      ///< [rad] accepted angle while hanging still (8 degrees).
    Micros rest_time = 1000000;        ///< How long the arm must hang still before a run.
};

/// Operating mode of the supervisor.
enum class Mode : std::uint8_t { Disarmed, Arming, Active, Fault, Recovering };

/// Everything the supervisor looks at in one cycle.
struct SupervisorInput {
    Micros now = 0;                ///< Start of the cycle.
    DriveFeedback drive;           ///< Newest feedback of the drive.
    ArmSample arm;                 ///< Reading of the arm encoder, if there is one.
    bool estop_closed = false;     ///< Stop button released and its wire intact.
    bool arm_request = false;      ///< Operator button; acts on the rising edge.
    bool reset_request = false;    ///< Operator button; acts on the rising edge.
    bool stop_request = false;     ///< Operator stop; latches a fault in every mode.
    bool operator_present = true;  ///< False once the operator screen has gone silent.
};

/// Decision for one cycle.
struct SupervisorOutput {
    DriveAction action = DriveAction::Silent;  ///< What to send to the drive.
    double torque = 0.0;                       ///< [N m]
};

/**
 * @brief Latching safety state machine that has the last word on every torque.
 *
 * Call observe() with the newest readings, let the controller compute a torque from angle() and
 * speed(), then call decide() and send exactly what it returns. The class has no I/O and no clock,
 * so tests can replay any case.
 */
class SafetySupervisor {
  public:
    /// @throws std::invalid_argument if the angle window is empty.
    explicit SafetySupervisor(const SafetyConfig& config);

    /// Takes in the readings of one cycle: updates angle() and speed() and checks every limit.
    void observe(const SupervisorInput& in);

    /**
     * @brief Ends the cycle that observe() began and returns what to send.
     * @param requested_torque Torque from the controller [N m]; ignored unless mode() is Active.
     */
    SupervisorOutput decide(double requested_torque);

    /// Current mode; torque is possible only in Mode::Active.
    Mode mode() const { return mode_; }
    /// Latched faults, or while disarmed the reasons that block arming.
    std::uint32_t faults() const { return faults_; }
    double angle() const { return angle_; }  ///< [rad] unwrapped arm angle.
    double speed() const { return speed_; }  ///< [rad/s] filtered arm speed.

  private:
    std::uint32_t check(const SupervisorInput& in);
    double nearestTurn(double angle) const;
    void track(double angle, Micros stamp);
    void updateAngle(const SupervisorInput& in);
    SupervisorOutput trip(std::uint32_t faults);

    SafetyConfig cfg_;
    Mode mode_ = Mode::Disarmed;
    std::uint32_t faults_ = kNone;
    SupervisorInput input_;          ///< Readings of the current cycle.
    std::uint32_t now_bad_ = kNone;  ///< Faults present in the current cycle.
    Micros gap_ = 0;                 ///< Time since the previous cycle.
    bool arm_edge_ = false;
    bool reset_edge_ = false;
    Micros last_time_ = -1;
    Micros mode_since_ = 0;
    /// Counts identical readings. A working AS5048A flickers by a few counts from noise.
    struct FrozenCheck {
        Micros stamp = -1;
        double value = 0.0;
        int repeats = 0;
        void add(double reading, Micros time);
    };

    RestCheck rest_;
    FrozenCheck motor_frozen_;
    FrozenCheck arm_frozen_;
    Micros angle_time_ = -1;
    int bad_arm_ = 0;
    int bad_magnet_ = 0;
    int disagree_ = 0;
    int estop_sent_ = 0;
    int zero_sent_ = 0;
    bool have_angle_ = false;
    bool last_arm_request_ = true;
    bool last_reset_request_ = true;
    double angle_ = 0.0;
    double speed_ = 0.0;
    double torque_ = 0.0;
};

}  // namespace pendulum::hw
