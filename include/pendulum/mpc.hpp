/**
 * @file mpc.hpp
 * @brief Model predictive control with torque limits.
 */
#pragma once

#include "pendulum/linear_model.hpp"
#include "pendulum/tracking_controller.hpp"

namespace pendulum {

/// Cost of the errors and of the torque, both links together.
QuadraticCost<4, 2> trackingCost(const DoublePendulum& model, const TorqueLimits<2>& limits,
                                 double bandwidth);

/**
 * @brief Model predictive feedback around a moving reference.
 *
 * Each period it linearises the pendulum at the reference and minimises
 * \f[ \sum_{k=0}^{N-1}\left(e_k^\top Q e_k + v_k^\top R v_k\right) + e_N^\top P e_N \f]
 * over N future corrections v that keep both motors within their limits, and returns the first.
 * P is the Riccati solution, so away from the limits it equals the infinite-horizon LQR of the
 * present pose. One step of the prediction spans several control periods, which looks further ahead
 * for the same work.
 *
 * correction() allocates no memory.
 */
class MpcLaw final : public FeedbackLaw {
  public:
    static constexpr int kHorizon = 10;               ///< Steps of the prediction.
    static constexpr int kVariables = 2 * kHorizon;   ///< Size of the optimisation problem.
    static constexpr double kPredictionStep = 0.010;  ///< Length of one step [s].

    /**
     * @param model Pendulum model.
     * @param cost  Weights Q and R, for example from trackingCost().
     */
    MpcLaw(const DoublePendulum& model, const QuadraticCost<4, 2>& cost);

    Vector<2> correction(const TrackingProblem& problem) override;
    void reset() override { plan_.setZero(); }

    /// False if the last solve stopped early. Its torque still respects the limits.
    bool converged() const { return converged_; }

  private:
    DoublePendulum model_;
    QuadraticCost<4, 2> cost_;
    Vector<kVariables> plan_ = Vector<kVariables>::Zero();
    bool converged_ = true;
};

}  // namespace pendulum
