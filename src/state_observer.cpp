#include "pendulum/state_observer.hpp"

#include <Eigen/LU>

#include "pendulum/integrator.hpp"
#include "validation.hpp"

namespace pendulum {

StateObserver::StateObserver(const DoublePendulum& model, double period, const ObserverNoise& noise)
    : model_(model), period_(period) {
    detail::requirePositive(noise.angle, "observer angle noise");
    detail::requirePositive(noise.acceleration, "observer acceleration noise");
    detail::requirePositive(noise.load, "observer load noise");
    // The filter is the regulator of the transposed system. The pose hardly matters: between two
    // readings the links move by a small part of a radian.
    LinearModel<6, 4> continuous;  // Angles, speeds and unexplained accelerations.
    continuous.a.setZero();
    continuous.a.topLeftCorner<4, 4>() = model.linearize(Vector<4>::Zero(), Vector<2>::Zero()).a;
    continuous.a.block<2, 2>(2, 4).setIdentity();
    continuous.b.setZero();
    continuous.b.bottomRows<4>().setIdentity();
    const LinearModel<6, 4> discrete = discretize(continuous, period);

    LinearModel<6, 2> transposed;
    transposed.a = discrete.a.transpose();
    transposed.b.setZero();
    transposed.b.topRows<2>().setIdentity();
    QuadraticCost<6, 2> cost;
    // White noise of density s held over a period T has the variance s^2 / T.
    Vector<4> variance;
    variance << Vector<2>::Constant(noise.acceleration * noise.acceleration / period),
        Vector<2>::Constant(noise.load * noise.load / period);
    cost.q = discrete.b * variance.asDiagonal() * discrete.b.transpose();
    cost.r = noise.angle * noise.angle * Matrix<2, 2>::Identity();
    const Matrix<6, 6> covariance = solveDare(transposed, cost);
    const Matrix<2, 2> innovation = covariance.topLeftCorner<2, 2>() + cost.r;
    gain_ = covariance.leftCols<2>() * innovation.inverse();
}

void StateObserver::reset(const Vector<2>& angles) {
    state_ << angles, 0.0, 0.0;
    unexplained_.setZero();
}

const Vector<4>& StateObserver::update(const Vector<2>& angles, const Vector<2>& torque) {
    const Vector<2> load = model_.massMatrix(state_(0) - state_(1)) * unexplained_;
    state_ = rk4Step(model_, state_, Vector<2>(torque + load), period_);
    const Vector<2> error = angles - state_.head<2>();
    state_ += gain_.topRows<4>() * error;
    unexplained_ += gain_.bottomRows<2>() * error;
    return state_;
}

}  // namespace pendulum
