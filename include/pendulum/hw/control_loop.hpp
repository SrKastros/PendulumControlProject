/**
 * @file control_loop.hpp
 * @brief One control cycle: read, supervise, compute, supervise again, send.
 */
#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/drive_law.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/hw/ring_buffer.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/reference_generator.hpp"
#include "pendulum/state_observer.hpp"

namespace pendulum::hw {

/// A controller and the name the operator sees.
struct NamedController {
    std::string name;                        ///< Short name such as "mpc".
    std::unique_ptr<Controller> controller;  ///< Never null.
};

/// What the operator wants one link to do.
struct MotionCommand {
    int link = 0;        ///< 0 for the upper link, 1 for the lower one.
    bool spin = false;   ///< Turn without end instead of going to an angle.
    double value = 0.0;  ///< Angle from hanging [rad], or speed [rad/s].
};

/// What happened in one cycle.
struct CycleReport {
    Micros time = 0;  ///< Start of the cycle.
    /// Estimated angles [rad] and speeds [rad/s] of both links, as the controllers see them.
    std::array<double, 4> state{};
    std::array<double, 2> reference{};  ///< Where both links should be [rad].
    std::array<double, 2> requested{};  ///< Torques the controller asked for, at the links [N m].
    /// Torques at the links [N m]: those the supervisor let through in torque mode, and those of
    /// the measured motor currents in the other modes.
    std::array<double, 2> torque{};
    ControlMode control = ControlMode::Torque;  ///< What the drive regulates.
    double bus_voltage = 0.0;                   ///< Supply at the drive [V].
    double compute_time = 0.0;                  ///< Time the controller took [us].
    Mode mode = Mode::Disarmed;                 ///< Supervisor mode after the cycle.
    std::uint32_t faults = kNone;               ///< Fault bits.
    std::size_t controller = 0;                 ///< Index of the selected controller.
    bool homed = false;                         ///< The link angles are known.
    bool lowering = false;                      ///< The motors are bringing both links down.
};

/**
 * @brief Runs the controllers behind the safety supervisor, on any MotorDrive.
 *
 * The simulated and the real rig use this same class. When the motors start they hold the links
 * where they are; motion begins with the first command(). The controllers see the estimate of a
 * StateObserver; the supervisor relies on the encoders alone. cycle() belongs to the control
 * thread, command() to one other thread; every other public function may be called from any thread
 * and only leaves a request for the next cycle.
 */
class ControlLoop {
  public:
    /**
     * @param model       Pendulum model for the observer.
     * @param drive       Drive of both motors.
     * @param estop       Stop button.
     * @param limits      Supervisor limits.
     * @param motion      Limits of planned motions.
     * @param controllers At least one controller; the first is selected.
     * @param tuning      Motors and belts, to turn measured currents into torque.
     * @param operator_timeout Longest silence of the operator screen [us].
     * @throws std::invalid_argument if a controller is missing or a limit is not valid.
     */
    ControlLoop(const DoublePendulum& model, MotorDrive& drive, EstopContact& estop,
                const SafetyConfig& limits, const MotionLimits& motion,
                std::vector<NamedController> controllers, const DriveTuning& tuning = {},
                Micros operator_timeout = 1'500'000);

    /// Runs one cycle. Call it once per control period with a time that never goes back.
    CycleReport cycle(Micros now);

    /**
     * @brief Moves a link. Ignored unless the motors run.
     * @return False if the command is not valid or too many are waiting.
     */
    bool command(const MotionCommand& motion);

    /// Asks to start the motors. Ignored unless everything is healthy.
    void requestArm() { arm_ = true; }
    /// Asks to clear the latched faults.
    void requestReset() { reset_ = true; }
    /// Stops both motors in any mode and latches a fault.
    void requestStop() { stop_ = true; }
    /// Brings both links down with the motors and then stops them. Only while the motors run.
    void requestLower() { lower_ = true; }
    /// The operator has looked: both links hang straight down and still.
    void confirmHanging() { hanging_ = true; }
    /// Tells the loop that the operator screen is still open.
    void keepAlive() { alive_ = true; }

    /**
     * @brief Selects a controller by name. It changes only while the motors are off.
     * @return False if there is no such controller.
     */
    bool selectController(const std::string& name);

    /// Names of the controllers, in the order of CycleReport::controller.
    std::vector<std::string> names() const;

  private:
    void estimate(const DriveFeedback& drive, Micros now);
    void takeCommands();
    /// Torque that acts at the links during the next period.
    Vector<2> appliedTorque(const JointCommand& command, const DriveFeedback& drive) const;
    /// Moves a decision of the supervisor to the motor's side of the belts.
    DriveCommand toMotors(const SupervisorOutput& decision, const DriveFeedback& drive) const;

    MotorDrive& drive_;
    EstopContact& estop_;
    SafetySupervisor supervisor_;
    StateObserver observer_;
    ReferenceGenerator generator_;
    std::vector<NamedController> controllers_;
    double gear_ratio_;
    double torque_per_ampere_;  ///< At the link [N m/A].
    Micros operator_timeout_;
    Micros last_alive_ = -1;
    std::size_t active_ = 0;
    Vector<2> torque_ = Vector<2>::Zero();  ///< Torque sent in the last cycle [N m].
    RingBuffer<MotionCommand, 16> commands_;
    std::atomic<std::size_t> wanted_{0};
    std::atomic<bool> arm_{false};
    std::atomic<bool> reset_{false};
    std::atomic<bool> stop_{false};
    std::atomic<bool> lower_{false};
    std::atomic<bool> hanging_{false};
    std::atomic<bool> alive_{false};
    bool started_ = false;   ///< The observer follows the angles of the present home position.
    bool lowering_ = false;  ///< The motors are bringing the links down.
};

/// Short name of a supervisor mode, such as "disarmed".
const char* modeName(Mode mode);

}  // namespace pendulum::hw
