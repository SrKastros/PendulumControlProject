/// @file safety_supervisor.hpp
/// @brief Decides every cycle whether the motor may produce torque.
#pragma once

#include <cstdint>
#include <optional>

#include "pendulum/hw/rest_check.hpp"
#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// @brief Limits. The defaults suit a ReadyToSky 5010 360 KV motor on 24 V (assumed values).
struct SafetyConfig {
    Micros period = 2000;              ///< Control period.
    Micros max_period = 6000;          ///< Longest accepted gap between cycles.
    Micros heartbeat_timeout = 35000;  ///< Three missed 10 ms heartbeats.
    Micros angle_timeout = 10000;      ///< Five missed 2 ms angle frames.
    Micros bus_timeout = 50000;        ///< Five missed 10 ms bus frames.
    Micros turns_timeout = 100000;     ///< Silence after which the shoulder's turns are unknown.
    Micros arm_timeout = 200000;       ///< Longest wait for closed loop.
    Micros recover_timeout = 100000;   ///< Longest wait for errors to clear.
    int bad_samples = 3;               ///< Consecutive bad cycles before a sensor fault.
    int frozen_samples = 10;           ///< Identical readings that mean a frozen encoder.
    int estop_repeats = 3;             ///< Emergency stop frames sent before going silent.
    int zero_torque_cycles = 5;        ///< Zero torque cycles sent before arming.
    double shoulder_travel = 5.76;     ///< [rad] largest turn from hanging (330 degrees).
    double balance_window = 0.0;       ///< [rad] both links stay this close to upright; 0 is off.
    double shoulder_speed = 22.0;      ///< [rad/s] highest speed of the upper link.
    double elbow_speed = 60.0;         ///< [rad/s] highest speed between the links.
    double elbow_jump = 0.5;           ///< [rad] change in one cycle that must be a bad reading.
    double arming_speed = 1.0;         ///< [rad/s] highest speed at which arming is allowed.
    double torque_limit = 0.10;        ///< [N m]
    double torque_rate = 10.0;         ///< [N m/s]
    double bus_min = 20.0;             ///< [V]
    double bus_max = 25.5;             ///< [V]
    double speed_filter = 0.010;       ///< [s] time constant of the speed estimates.
    double rest_shoulder = 0.14;       ///< [rad] accepted shoulder angle at rest (8 degrees).
    double rest_lower = 0.052;         ///< [rad] accepted angle of the lower link (3 degrees).
    Micros rest_time = 1000000;        ///< How long both links must hang still before a run.
    double lean_window = 0.52;         ///< [rad] both links this close to upright are balanced.
    double lean_filter = 1.0;          ///< [s] time constant of the lower link's average angle.
    double lean_limit = 0.052;         ///< [rad] largest average angle of the lower link.
};

/// Operating mode of the supervisor.
enum class Mode : std::uint8_t { Disarmed, Arming, Active, Fault, Recovering };

/// Everything the supervisor looks at in one cycle.
struct SupervisorInput {
    Micros now = 0;                ///< Start of the cycle.
    DriveFeedback drive;           ///< Newest feedback of the drive.
    ElbowSample elbow;             ///< Reading of the elbow encoder.
    bool estop_closed = false;     ///< Stop button released and its wire intact.
    bool arm_request = false;      ///< Operator button; acts on the rising edge.
    bool reset_request = false;    ///< Operator button; acts on the rising edge.
    bool stop_request = false;     ///< Operator stop; latches a fault in every mode.
    bool cable_checked = false;    ///< Operator: cable unwound and both links hanging.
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
 * Call observe() with the newest readings, let the controller compute a torque, then call decide()
 * and send exactly what it returns. The class has no I/O and no clock, so tests can replay any
 * case.
 *
 * It counts the turns of the shoulder in every mode and never drops one, because its cable winds
 * up. The encoders cannot tell a full turn from none. So after a start, or after the drive was
 * silent, the operator has to look at the cable before the motor can be armed.
 *
 * It also notices a magnet that slips slowly. Nothing drives the elbow, so a balanced lower link is
 * upright on average, whatever the controller does. If its average reading is not, an encoder is
 * wrong.
 */
class SafetySupervisor {
  public:
    /// @throws std::invalid_argument if the travel, window or a speed limit is not valid.
    explicit SafetySupervisor(const SafetyConfig& config);

    /// Takes in the readings of one cycle: updates the angles and speeds and checks every limit.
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
    double shoulder() const { return shoulder_.angle; }       ///< [rad] with full turns.
    double elbow() const { return elbow_.angle; }             ///< [rad] with full turns.
    double shoulderSpeed() const { return shoulder_.speed; }  ///< [rad/s] filtered.
    double elbowSpeed() const { return elbow_.speed; }        ///< [rad/s] filtered.
    double averageLean() const { return lean_; }  ///< [rad] lower link, while it is balanced.

  private:
    std::uint32_t check(const SupervisorInput& in);
    void updateAngles(const SupervisorInput& in);
    void updateLean();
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
    /// Follows one encoder: counts its turns, filters its speed and notices a frozen reading.
    struct Joint {
        Micros stamp = -1;
        double reading = 0.0;
        double angle = 0.0;
        double speed = 0.0;
        int repeats = 0;  ///< Identical readings. A working AS5048A flickers by a few counts.
        void add(double wrapped, Micros time, double filter);
    };

    RestCheck rest_;
    Joint shoulder_;
    Joint elbow_;
    bool turns_known_ = false;
    Micros cable_checked_ = -1;         ///< When the operator last confirmed the cable.
    std::optional<double> last_elbow_;  ///< Last valid reading, even if it was a jump.
    double lean_ = 0.0;
    int bad_elbow_ = 0;
    int bad_magnet_ = 0;
    int estop_sent_ = 0;
    int zero_sent_ = 0;
    bool last_arm_request_ = true;
    bool last_reset_request_ = true;
    double torque_ = 0.0;
};

}  // namespace pendulum::hw
