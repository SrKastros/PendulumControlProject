/// @file safety_supervisor.hpp
/// @brief Decides every cycle whether the motors may run.
#pragma once

#include <array>
#include <cstdint>

#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// @brief Limits. The defaults suit two 5010 360 KV motors on 24 V behind belts of 3.75 to 1.
struct SafetyConfig {
    Micros period = kControlPeriod.count();  ///< Control period.
    Micros max_period = 12000;               ///< Longest accepted gap between cycles.
    Micros heartbeat_timeout = 35000;        ///< Three missed 10 ms heartbeats.
    Micros angle_timeout = 18000;            ///< Four missed 4 ms angle frames.
    Micros bus_timeout = 90000;              ///< Four missed 20 ms bus frames.
    Micros home_timeout = 45000;      ///< Silence in which a motor could turn half a turn unseen.
    Micros arm_timeout = 200000;      ///< Longest wait for closed loop.
    Micros recover_timeout = 100000;  ///< Longest wait for errors to clear.
    int frozen_samples = 10;          ///< Identical readings that mean a frozen encoder.
    int estop_repeats = 3;            ///< Emergency stop frames sent before going silent.
    int zero_torque_cycles = 5;       ///< Zero torque cycles sent before arming.
    double gear_ratio = 3.75;         ///< Motor turns per turn of the link.
    double home_step = kPi / 2.0;   ///< [rad] motor angles between which a hanging link can stand.
    double home_tolerance = 0.105;  ///< [rad] accepted angle of a hanging link (6 degrees).
    double link_speed = 16.0;       ///< [rad/s] highest speed of either link.
    double motor_jump = 1.3;        ///< [rad] motor motion in one cycle that must be an error.
    double off_reference = 0.6;     ///< [rad] largest distance of a link from its reference.
    double arming_speed = 0.5;      ///< [rad/s] highest speed at which arming is allowed.
    double torque_limit = 0.40;     ///< [N m] at each link.
    double torque_rate = 40.0;      ///< [N m/s] at each link.
    double bus_min = 20.0;          ///< [V]
    double bus_max = 27.0;          ///< [V]
    double speed_filter = 0.010;    ///< [s] time constant of the speed estimates.
};

/// Operating mode of the supervisor.
enum class Mode : std::uint8_t { Disarmed, Arming, Active, Fault, Recovering };

/// Everything the supervisor looks at in one cycle.
struct SupervisorInput {
    Micros now = 0;                  ///< Start of the cycle.
    DriveFeedback drive;             ///< Newest feedback of the drive.
    bool estop_released = false;     ///< Stop button released.
    bool arm_request = false;        ///< Operator button; acts on the rising edge.
    bool reset_request = false;      ///< Operator button; acts on the rising edge.
    bool stop_request = false;       ///< Operator stop; latches a fault in every mode.
    bool hanging_confirmed = false;  ///< Operator: both links hang straight down and still.
    bool operator_present = true;    ///< False once the operator screen has gone silent.
    ControlMode mode =
        ControlMode::Torque;  ///< Mode of the selected controller, for the next start.
};

/// What the controller wants in one cycle.
struct ControlRequest {
    JointCommand command;                     ///< Its output, at the links.
    Vector<2> reference = Vector<2>::Zero();  ///< Where the links should be [rad].
};

/// Decision for one cycle.
struct SupervisorOutput {
    DriveAction action = DriveAction::Silent;  ///< What to send to both axes.
    JointCommand command;                      ///< Set points at the links.
};

/**
 * @brief Latching safety state machine that has the last word on every command.
 *
 * Call observe() with the newest readings, let the controller compute the torques, then call
 * decide() and send exactly what it returns. The class has no I/O and no clock, so tests can
 * replay any case.
 *
 * Only the motors have encoders. With a ratio of 3.75 a motor stands at one of four angles, 90
 * degrees apart, whenever its link hangs, so a reading alone does not tell the link angle. After a
 * start, or after the drive was silent, the operator therefore hangs both links straight and
 * confirms it. The nearest of the four angles then gives the exact zero: an operator who is off by
 * less than 12 degrees cannot choose a wrong one, and more than SafetyConfig::home_tolerance is
 * refused. From then on the supervisor counts every turn.
 *
 * In torque mode the supervisor limits the torque and how fast it changes. In velocity and position
 * mode the drive closes the loop itself: the supervisor then keeps the set points close to the
 * links and below the speed limit, and the torque is bounded by the current limit of the drive.
 * The mode is fixed while the motors run.
 *
 * A belt that slips afterwards is invisible to the motor encoders. It shows as links that do not
 * hang straight at the next start.
 */
class SafetySupervisor {
  public:
    /// @throws std::invalid_argument if a limit is not positive.
    explicit SafetySupervisor(const SafetyConfig& config);

    /// Takes in the readings of one cycle: updates the angles and speeds and checks every limit.
    void observe(const SupervisorInput& in);

    /**
     * @brief Ends the cycle that observe() began and returns what to send.
     * @param request What the controller wants; ignored unless mode() is Active.
     */
    SupervisorOutput decide(const ControlRequest& request);

    /// Current mode; torque is possible only in Mode::Active.
    Mode mode() const { return mode_; }
    /// Latched faults, or while disarmed the reasons that block arming.
    std::uint32_t faults() const { return faults_; }
    /// Angle of both links with full turns [rad]. Only valid while homed().
    Vector<2> angles() const;
    /// Filtered speed of both links [rad/s].
    Vector<2> speeds() const;
    /// True while the link angles are known.
    bool homed() const { return homed_; }

  private:
    /// Follows one motor encoder: counts its turns, filters its speed and notices odd readings.
    struct Motor {
        Micros stamp = -1;
        double reading = 0.0;
        double angle = 0.0;  ///< [rad] with full turns.
        double speed = 0.0;
        double jump = 0.0;  ///< [rad] change at the last reading.
        int repeats = 0;    ///< Identical readings. A working AS5048A flickers by a few counts.
        void add(double wrapped, Micros time, double filter);
    };

    std::uint32_t check(const SupervisorInput& in) const;
    void updateAngles(const SupervisorInput& in);
    void home();
    SupervisorOutput trip(std::uint32_t faults);
    /// Command that keeps both links where they are, in the mode of this run.
    JointCommand hold() const;
    /// Brings a finite command within the limits.
    JointCommand limit(const JointCommand& wanted);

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

    std::array<Motor, kMotors> motors_;
    std::array<double, kMotors> home_{};  ///< Motor angle at which each link hangs [rad].
    bool homed_ = false;
    Micros confirmed_ = -1;        ///< When the operator last said that both links hang.
    std::uint32_t askew_ = kNone;  ///< Why the last confirmation was refused.
    int estop_sent_ = 0;
    int zero_sent_ = 0;
    ControlMode run_mode_ = ControlMode::Torque;  ///< Mode since the last start.
    bool last_arm_request_ = true;
    bool last_reset_request_ = true;
    Vector<2> torque_ = Vector<2>::Zero();
};

}  // namespace pendulum::hw
