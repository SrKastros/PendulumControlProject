/**
 * @file tracking_controller.hpp
 * @brief The part that all controllers share: feedforward, disturbance estimate and torque limits.
 */
#pragma once

#include <memory>

#include "pendulum/controller.hpp"
#include "pendulum/double_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// What a feedback law has to solve in one period.
struct TrackingProblem {
    Vector<4> error;        ///< State minus reference: two angles [rad], two rates [rad/s].
    Reference reference;    ///< Motion to follow.
    Vector<2> feedforward;  ///< Torque that the model needs for that motion [N m].
    Vector<2> lower;        ///< Smallest correction that the motors can add [N m].
    Vector<2> upper;        ///< Largest correction that the motors can add [N m].
};

/// Chooses the torque that brings the links back to the reference. PID, MPC and the network differ
/// only here.
class FeedbackLaw {
  public:
    virtual ~FeedbackLaw() = default;
    /// Returns the correction to add to the feedforward [N m].
    virtual Vector<2> correction(const TrackingProblem& problem) = 0;
    /// Clears all memory of past calls.
    virtual void reset() {}
};

/**
 * @brief Estimates a slowly changing torque that the model does not know, such as a load.
 *
 * It predicts the speeds one period ahead with the model and turns a share of each prediction
 * error into torque.
 */
class DisturbanceEstimator {
  public:
    /**
     * @param model  Pendulum model.
     * @param limits Largest estimate.
     * @param period Control period [s].
     * @param gain   Share of each prediction error, in [0, 1). Zero turns the estimate off.
     * @throws std::invalid_argument if a value is out of range.
     */
    DisturbanceEstimator(const DoublePendulum& model, const TorqueLimits<2>& limits, double period,
                         double gain);

    /// Compares a new state with the prediction and returns the estimate [N m].
    const Vector<2>& update(const Vector<4>& state);

    /// Stores what was sent to the motors after update(), for the next prediction.
    void applied(const Vector<4>& state, const Vector<2>& torque);

    /// Forgets everything.
    void reset();

    /// Latest estimate [N m].
    const Vector<2>& torque() const { return estimate_; }

  private:
    DoublePendulum model_;
    TorqueLimits<2> limits_;
    double period_;
    double gain_;
    Vector<2> estimate_ = Vector<2>::Zero();
    Vector<4> predicted_ = Vector<4>::Zero();
    bool has_prediction_ = false;
};

/**
 * @brief Follows a reference with the model's torque plus the correction of a feedback law.
 *
 * The output respects the torque limits. If the law returns a NaN or infinity, the output is NaN
 * until reset(), so the supervisor stops the motors instead of letting the links drop unnoticed.
 */
class TrackingController final : public Controller {
  public:
    /**
     * @param model            Pendulum model.
     * @param law              Feedback law; must not be null.
     * @param limits           Torque limits.
     * @param period           Control period [s].
     * @param disturbance_gain See DisturbanceEstimator.
     * @throws std::invalid_argument if the law is null or a value is out of range.
     */
    TrackingController(const DoublePendulum& model, std::unique_ptr<FeedbackLaw> law,
                       const TorqueLimits<2>& limits, double period, double disturbance_gain);

    JointCommand compute(const Vector<4>& state, const Reference& reference) override;
    void reset() override;

    /// Estimated outside torque on each link [N m].
    const Vector<2>& disturbance() const { return estimator_.torque(); }

  private:
    DoublePendulum model_;
    std::unique_ptr<FeedbackLaw> law_;
    TorqueLimits<2> limits_;
    DisturbanceEstimator estimator_;
    bool failed_ = false;
};

}  // namespace pendulum
