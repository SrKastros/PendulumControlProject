#include "pendulum/tracking_controller.hpp"

#include <limits>
#include <stdexcept>
#include <utility>

#include "pendulum/integrator.hpp"
#include "validation.hpp"

namespace pendulum {

DisturbanceEstimator::DisturbanceEstimator(const DoublePendulum& model,
                                           const TorqueLimits<2>& limits, double period,
                                           double gain)
    : model_(model), limits_(limits), period_(period), gain_(gain) {
    limits_.validate();
    detail::requirePositive(period, "period");
    if (!(gain >= 0.0 && gain < 1.0)) {
        throw std::invalid_argument("disturbance gain must be in [0, 1)");
    }
}

const Vector<2>& DisturbanceEstimator::update(const Vector<4>& state) {
    if (has_prediction_ && gain_ > 0.0) {
        const Vector<2> missed = (state - predicted_).tail<2>() / period_;
        estimate_ =
            limits_.clamp(estimate_ + gain_ * (model_.massMatrix(state(0) - state(1)) * missed));
    }
    return estimate_;
}

void DisturbanceEstimator::applied(const Vector<4>& state, const Vector<2>& torque) {
    if (gain_ > 0.0) {
        predicted_ = rk4Step(model_, state, Vector<2>(torque + estimate_), period_);
        has_prediction_ = true;
    }
}

void DisturbanceEstimator::reset() {
    estimate_.setZero();
    has_prediction_ = false;
}

TrackingController::TrackingController(const DoublePendulum& model,
                                       std::unique_ptr<FeedbackLaw> law,
                                       const TorqueLimits<2>& limits, double period,
                                       double disturbance_gain)
    : model_(model),
      law_(std::move(law)),
      limits_(limits),
      estimator_(model, limits, period, disturbance_gain) {
    if (!law_) {
        throw std::invalid_argument("a controller needs a feedback law");
    }
}

JointCommand TrackingController::compute(const Vector<4>& state, const Reference& reference) {
    const Vector<2>& disturbance = estimator_.update(state);
    TrackingProblem problem;
    problem.error = state - reference.state();
    problem.reference = reference;
    problem.feedforward = model_.inverse(reference);
    problem.lower = -limits_.max - problem.feedforward + disturbance;
    problem.upper = limits_.max - problem.feedforward + disturbance;
    const Vector<2> wanted = problem.feedforward + law_->correction(problem) - disturbance;
    failed_ = failed_ || !wanted.allFinite();
    if (failed_) {
        return JointCommand::ofTorque(
            Vector<2>::Constant(std::numeric_limits<double>::quiet_NaN()));
    }
    const Vector<2> torque = limits_.clamp(wanted);
    estimator_.applied(state, torque);
    return JointCommand::ofTorque(torque);
}

void TrackingController::reset() {
    law_->reset();
    estimator_.reset();
    failed_ = false;
}

}  // namespace pendulum
