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
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/state_observer.hpp"
#include "pendulum/swing_up.hpp"

namespace pendulum::hw {

/// A controller and the name the operator sees.
struct NamedController {
    std::string name;                              ///< Short name such as "mpc".
    std::unique_ptr<Controller<4, 1>> controller;  ///< Never null.
};

/// What happened in one cycle.
struct CycleReport {
    Micros time = 0;  ///< Start of the cycle.
    /// Estimated angles [rad] and speeds [rad/s] of both links, as the controllers see them.
    std::array<double, 4> state{};
    double requested = 0.0;        ///< Torque the controller asked for [N m].
    double torque = 0.0;           ///< Torque the supervisor let through [N m].
    double bus_voltage = 0.0;      ///< Supply at the drive [V].
    double compute_time = 0.0;     ///< Time the controller took [us].
    Mode mode = Mode::Disarmed;    ///< Supervisor mode after the cycle.
    std::uint32_t faults = kNone;  ///< Fault bits.
    std::size_t controller = 0;    ///< Index of the selected controller.
    bool lowering = false;         ///< The motor is bringing both links down.
};

/**
 * @brief Runs the controllers behind the safety supervisor, on any MotorDrive.
 *
 * The simulated and the real rig use this same class. The controllers see the estimate of a
 * StateObserver; the supervisor relies on the encoders alone. cycle() belongs to the control
 * thread; every other public function may be called from any thread and only leaves a request for
 * the next cycle.
 */
class ControlLoop {
  public:
    /**
     * @param model       Pendulum model for the observer.
     * @param drive       Motor drive.
     * @param elbow       Encoder of the elbow.
     * @param estop       Stop button.
     * @param limits      Supervisor limits.
     * @param controllers At least one controller; the first is selected.
     * @param operator_timeout Longest silence of the operator screen [us].
     * @throws std::invalid_argument if a controller is missing or a limit is not valid.
     */
    ControlLoop(const DoublePendulum& model, MotorDrive& drive, ElbowEncoder& elbow,
                EstopContact& estop, const SafetyConfig& limits,
                std::vector<NamedController> controllers, Micros operator_timeout = 1'500'000);

    /// Runs one cycle. Call it once per control period with a time that never goes back.
    CycleReport cycle(Micros now);

    /// Asks to arm the motor. Ignored unless everything is healthy.
    void requestArm() { arm_ = true; }
    /// Asks to clear the latched faults.
    void requestReset() { reset_ = true; }
    /// Stops the motor in any mode and latches a fault.
    void requestStop() { stop_ = true; }
    /// Brings both links down with the motor and then stops it. Only while the motor runs.
    void requestLower() { lower_ = true; }
    /// The operator has looked: the shoulder cable is unwound and both links hang down.
    void confirmCable() { cable_ = true; }
    /// Tells the loop that the operator screen is still open.
    void keepAlive() { alive_ = true; }

    /**
     * @brief Selects a controller by name. It changes only while the motor is off.
     * @return False if there is no such controller.
     */
    bool selectController(const std::string& name);

    /// Names of the controllers, in the order of CycleReport::controller.
    std::vector<std::string> names() const;

  private:
    void estimate(const DriveFeedback& drive, Micros now);

    MotorDrive& drive_;
    ElbowEncoder& elbow_encoder_;
    EstopContact& estop_;
    SafetySupervisor supervisor_;
    StateObserver observer_;
    SettleController settle_;
    std::vector<NamedController> controllers_;
    Micros operator_timeout_;
    Micros last_alive_ = -1;
    std::size_t active_ = 0;
    double torque_ = 0.0;  ///< Torque sent in the last cycle [N m].
    std::atomic<std::size_t> wanted_{0};
    std::atomic<bool> arm_{false};
    std::atomic<bool> reset_{false};
    std::atomic<bool> stop_{false};
    std::atomic<bool> lower_{false};
    std::atomic<bool> cable_{false};
    std::atomic<bool> alive_{false};
    bool started_ = false;   ///< The observer has its first angles.
    bool lowering_ = false;  ///< The motor is bringing the links down.
};

/// Short name of a supervisor mode, such as "disarmed".
const char* modeName(Mode mode);

}  // namespace pendulum::hw
