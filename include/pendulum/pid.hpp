/**
 * @file pid.hpp
 * @brief PID control of both joints with the coupling of the links taken out.
 */
#pragma once

#include "pendulum/tracking_controller.hpp"

namespace pendulum {

/**
 * @brief One PID loop per joint, multiplied by the mass matrix.
 *
 * With the feedforward this is computed-torque control: each joint error then behaves like a
 * separate third-order system. The gains place all three poles of it at one bandwidth, so there is
 * a single number to tune.
 */
class PidLaw final : public FeedbackLaw {
  public:
    /**
     * @param model     Pendulum model.
     * @param bandwidth Place of the three poles [rad/s].
     * @param period    Control period [s].
     * @throws std::invalid_argument if a value is not positive.
     */
    PidLaw(const DoublePendulum& model, double bandwidth, double period);

    /// Computes the correction [N m] and advances the integral, unless a motor is at its limit.
    Vector<2> correction(const TrackingProblem& problem) override;
    void reset() override { integral_.setZero(); }

  private:
    DoublePendulum model_;
    double bandwidth_;
    double period_;
    Vector<2> integral_ = Vector<2>::Zero();  ///< Integral of the angle errors [rad s].
};

}  // namespace pendulum
