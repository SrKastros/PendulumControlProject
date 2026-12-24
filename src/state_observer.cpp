#include "pendulum/state_observer.hpp"

#include <Eigen/LU>

#include "pendulum/integrator.hpp"
#include "validation.hpp"

namespace pendulum {

StateObserver::StateObserver(const DoublePendulum& model, double period, const ObserverNoise& noise)
    : model_(model), period_(period) {
    detail::requirePositive(noise.angle, "observer angle noise");
    detail::requirePositive(noise.acceleration, "observer acceleration noise");
    // The filter is the regulator of the transposed system. Upright is where accuracy counts.
    const auto upright = DoublePendulum::upright();
    LinearModel<4, 2> continuous;
    continuous.a = model.linearize(upright.state, upright.input).a;
    continuous.b.setZero();
    continuous.b.bottomRows<2>().setIdentity();
    const LinearModel<4, 2> discrete = discretize(continuous, period);

    LinearModel<4, 2> transposed;
    transposed.a = discrete.a.transpose();
    transposed.b.setZero();
    transposed.b.topRows<2>().setIdentity();
    QuadraticCost<4, 2> cost;
    // White noise of density s held over a period T has the variance s^2 / T.
    cost.q = noise.acceleration * noise.acceleration / period * discrete.b * discrete.b.transpose();
    // The elbow angle is the sum of two encoder readings, so it carries the noise of both.
    cost.r << 1.0, 1.0, 1.0, 2.0;
    cost.r *= noise.angle * noise.angle;
    const Matrix<4, 4> covariance = solveDare(transposed, cost);
    const Matrix<2, 2> innovation = covariance.topLeftCorner<2, 2>() + cost.r;
    gain_ = covariance.leftCols<2>() * innovation.inverse();
}

void StateObserver::reset(const Vector<2>& angles) { state_ << angles, 0.0, 0.0; }

const Vector<4>& StateObserver::update(const Vector<2>& angles, double torque) {
    state_ = rk4Step(model_, state_, Vector<1>(torque), period_);
    const Vector<2> error(wrapAngle(angles(0) - state_(0)), wrapAngle(angles(1) - state_(1)));
    // Taking the turns from the caller keeps both counts of full turns equal.
    state_.head<2>() = angles - error;
    state_ += gain_ * error;
    return state_;
}

}  // namespace pendulum
