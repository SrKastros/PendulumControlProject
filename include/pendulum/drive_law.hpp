/**
 * @file drive_law.hpp
 * @brief The control law inside the ODrive, shared by every simulation and by the observer.
 *
 * It follows Controller::update() of the ODrive firmware 0.5: a proportional position loop around a
 * proportional-integral speed loop, then the speed and current limits. The Python package has the
 * same law for many robots at once, and a test compares both.
 */
#pragma once

#include <array>

#include "pendulum/command.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// Gains and limits of one axis, in the units of the ODrive (turns of the motor).
struct AxisTuning {
    double position_gain = 20.0;       ///< `pos_gain` [(turn/s)/turn]
    double velocity_gain = 0.10;       ///< `vel_gain` [N m/(turn/s)]
    double integrator_gain = 1.0;      ///< `vel_integrator_gain` [N m/turn]
    double speed_limit = 10.0;         ///< `vel_limit` [turn/s]
    double torque_limit = 0.11486111;  ///< Current limit times torque constant [N m]
};

/// Set points of one axis, in the units of the ODrive.
struct AxisSetpoint {
    ControlMode mode = ControlMode::Torque;  ///< `control_mode`
    double position = 0.0;                   ///< `input_pos` [turn]
    double velocity = 0.0;                   ///< `input_vel` [turn/s]
    double torque = 0.0;                     ///< `input_torque` [N m]
};

/// Control law of one axis. It has one state, the integral of the speed loop.
class AxisLaw {
  public:
    /**
     * @brief Computes the motor torque for one step.
     * @param setpoint Set points of the axis.
     * @param position Measured motor position [turn].
     * @param velocity Measured motor speed [turn/s].
     * @param tuning   Gains and limits.
     * @param step     Time since the last call [s].
     * @return Motor torque [N m].
     */
    double update(const AxisSetpoint& setpoint, double position, double velocity,
                  const AxisTuning& tuning, double step);

    /// Clears the integral, as starting closed-loop control does.
    void reset() { integral_ = 0.0; }

    /// Torque of the speed integrator [N m].
    double integral() const { return integral_; }

  private:
    double integral_ = 0.0;
};

/// Both axes behind their belts.
struct DriveTuning {
    double gear_ratio = 3.75;           ///< Motor turns per turn of its link.
    double torque_constant = 0.022972;  ///< Of both motors [N m/A].
    /// Motor 2 turns a much lighter link, so its speed loop needs a lower gain.
    std::array<AxisTuning, 2> axes = {{{20.0, 0.10, 1.0}, {20.0, 0.025, 0.25}}};
};

/**
 * @brief The drive as a function from commands to torques, for simulations without a CAN bus.
 *
 * Works at the links. hw::OdriveModel adds everything around it: messages, encoders, watchdog and
 * errors.
 */
class DriveStage {
  public:
    /**
     * @param tuning Gains, limits and belt ratio.
     * @throws std::invalid_argument if the ratio or a limit is not positive or a gain is negative.
     */
    explicit DriveStage(const DriveTuning& tuning);

    /**
     * @brief Torque that both drives give at their links [N m].
     * @param command Command being held.
     * @param state   Angles and speeds of both links.
     * @param step    Time since the last call [s].
     */
    Vector<2> torque(const JointCommand& command, const Vector<4>& state, double step);

    /// Clears both integrals.
    void reset();

  private:
    DriveTuning tuning_;
    std::array<AxisLaw, 2> axes_;
};

}  // namespace pendulum
