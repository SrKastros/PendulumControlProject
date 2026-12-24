/**
 * @file pid.hpp
 * @brief PID angle controller for the single pendulum, and its gain design.
 */
#pragma once

#include "pendulum/controller.hpp"
#include "pendulum/single_pendulum.hpp"

namespace pendulum {

/// Gains of the PID controller.
struct PidGains {
    double proportional;  ///< Torque per angle error [N m/rad].
    double integral;      ///< Torque per accumulated angle error [N m/(rad s)].
    double derivative;    ///< Torque per rate [N m s/rad].
};

/// Closed-loop poles requested from designPid().
struct PidPoles {
    double natural_frequency;  ///< Frequency of the complex pair [rad/s].
    double damping_ratio;      ///< Damping of the complex pair.
    double integral_pole;      ///< Magnitude of the real pole of the integral action [rad/s].
};

/**
 * @brief Chooses the PID gains that place the three closed-loop poles.
 *
 * Matches \f$s^3 + \ldots\f$ of the linearised loop with
 * \f$(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p)\f$.
 *
 * @throws std::invalid_argument if a requested pole is not stable.
 */
PidGains designPid(const LinearModel<2, 1>& continuous, const PidPoles& poles);

/**
 * @brief PID control of the pendulum angle around an equilibrium.
 *
 * - The equilibrium torque is fed forward, so the integral only handles model errors.
 * - The derivative acts on the measured rate, so a change of target causes no torque spike.
 * - The integral stops growing while the torque is saturated in the same direction.
 */
class PidController final : public Controller<2, 1> {
  public:
    /**
     * @param gains  Controller gains.
     * @param target Equilibrium to hold.
     * @param limits Torque limits.
     * @param period Time between calls to compute() [s].
     * @throws std::invalid_argument if a gain, the limits or the period is invalid.
     */
    PidController(const PidGains& gains, const Equilibrium<2, 1>& target,
                  const TorqueLimits<1>& limits, double period);

    /// Computes the torque for the measured angle and rate [N m].
    Vector<1> compute(const Vector<2>& state) override;

    /// Clears the integral.
    void reset() override;

  private:
    PidGains gains_;
    Equilibrium<2, 1> target_;
    TorqueLimits<1> limits_;
    double period_;
    double integral_torque_ = 0.0;
};

}  // namespace pendulum
