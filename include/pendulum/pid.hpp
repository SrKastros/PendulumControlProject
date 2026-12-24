/**
 * @file pid.hpp
 * @brief PID control of the shoulder with a second PD loop on the elbow.
 */
#pragma once

#include "pendulum/controller.hpp"
#include "pendulum/linear_model.hpp"

namespace pendulum {

/// Gains of the two loops. Both act on the one motor.
struct PidGains {
    double shoulder_proportional;  ///< [N m/rad]
    double shoulder_integral;      ///< [N m/(rad s)]
    double shoulder_derivative;    ///< [N m s/rad]
    double elbow_proportional;     ///< [N m/rad]
    double elbow_derivative;       ///< [N m s/rad]
};

/**
 * @brief Chooses the gains for a linear model and a cost.
 *
 * One PID loop cannot hold two links with one motor, and tuning five gains by hand is hopeless.
 * They come from the linear-quadratic regulator of the model with the integral of the shoulder
 * angle added as a fifth state.
 *
 * @param model         Continuous-time model about upright.
 * @param cost          Weights of the four states and of the torque.
 * @param integral_cost Weight of the integral of the shoulder angle.
 * @param period        Control period [s].
 */
PidGains designPid(const LinearModel<4, 1>& model, const QuadraticCost<4, 1>& cost,
                   double integral_cost, double period);

/// PID on the shoulder angle plus PD on the angle of the lower link.
class PidController final : public Controller<4, 1> {
  public:
    /**
     * @param gains  Gains.
     * @param target Equilibrium to hold.
     * @param limits Torque limits.
     * @param period Control period [s].
     * @throws std::invalid_argument if a gain, limit or the period is invalid.
     */
    PidController(const PidGains& gains, const Equilibrium<4, 1>& target,
                  const TorqueLimits<1>& limits, double period);

    /// Computes the torque [N m] and advances the integral, unless the torque is at its limit.
    Vector<1> compute(const Vector<4>& state) override;
    void reset() override { integral_ = 0.0; }

  private:
    PidGains gains_;
    Equilibrium<4, 1> target_;
    TorqueLimits<1> limits_;
    double period_;
    double integral_ = 0.0;  ///< Integral of the shoulder error [rad s].
};

}  // namespace pendulum
