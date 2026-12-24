#include "pendulum/double_pendulum.hpp"

#include <Eigen/LU>
#include <cmath>

#include "validation.hpp"

namespace pendulum {

namespace {

void validateLink(const LinkParameters& link) {
    detail::requirePositive(link.mass, "link mass");
    detail::requirePositive(link.com_distance, "link com_distance");
    detail::requireNonNegative(link.com_inertia, "link com_inertia");
    detail::requireNonNegative(link.viscous_friction, "link viscous_friction");
    detail::requireNonNegative(link.coulomb_friction, "link coulomb_friction");
}

}  // namespace

void DoublePendulumParameters::validate() const {
    validateLink(upper);
    validateLink(lower);
    detail::requirePositive(upper_length, "upper_length");
    detail::requireNonNegative(gravity, "gravity");
}

DoublePendulum::DoublePendulum(const DoublePendulumParameters& parameters)
    : parameters_(parameters) {
    parameters_.validate();
    const LinkParameters& up = parameters_.upper;
    const LinkParameters& low = parameters_.lower;
    const double length = parameters_.upper_length;

    inertia_upper_ =
        up.com_inertia + up.mass * up.com_distance * up.com_distance + low.mass * length * length;
    inertia_lower_ = low.com_inertia + low.mass * low.com_distance * low.com_distance;
    coupling_ = low.mass * length * low.com_distance;
    gravity_ << (up.mass * up.com_distance + low.mass * length) * parameters_.gravity,
        low.mass * low.com_distance * parameters_.gravity;
}

Matrix<2, 2> DoublePendulum::massMatrix(double difference) const {
    const double off_diagonal = coupling_ * std::cos(difference);
    Matrix<2, 2> mass;
    mass << inertia_upper_, off_diagonal,  //
        off_diagonal, inertia_lower_;
    return mass;
}

Vector<2> DoublePendulum::friction(const Vector<2>& rates) const {
    const auto joint = [](const LinkParameters& link, double rate) {
        return link.viscous_friction * rate +
               link.coulomb_friction * std::tanh(rate / kFrictionSpeed);
    };
    const double shoulder = joint(parameters_.upper, rates(0));
    const double elbow = joint(parameters_.lower, rates(1) - rates(0));
    return {shoulder - elbow, elbow};
}

DoublePendulum::State DoublePendulum::derivative(const State& state, const Input& torque,
                                                 const Vector<2>& push) const {
    const Vector<2> rates = state.tail<2>();
    const double sine = coupling_ * std::sin(state(0) - state(1));
    const Vector<2> centrifugal(sine * rates(1) * rates(1), -sine * rates(0) * rates(0));
    const Vector<2> gravity(gravity_(0) * std::sin(state(0)), gravity_(1) * std::sin(state(1)));
    const Vector<2> net =
        Vector<2>(torque(0), 0.0) + push - friction(rates) - centrifugal - gravity;

    State result;
    result << rates, massMatrix(state(0) - state(1)).inverse() * net;
    return result;
}

double DoublePendulum::energy(const State& state) const {
    const Vector<2> rates = state.tail<2>();
    const double kinetic = 0.5 * rates.dot(massMatrix(state(0) - state(1)) * rates);
    const double potential =
        gravity_(0) * (1.0 - std::cos(state(0))) + gravity_(1) * (1.0 - std::cos(state(1)));
    return kinetic + potential;
}

double DoublePendulum::power(const State& state, const Input& torque) const {
    const Vector<2> rates = state.tail<2>();
    return rates(0) * torque(0) - rates.dot(friction(rates));
}

LinearModel<4, 1> DoublePendulum::linearize(const State& state, const Input& torque) const {
    const double difference = state(0) - state(1);
    const double sine = coupling_ * std::sin(difference);
    const double cosine = coupling_ * std::cos(difference);
    const Vector<2> rates = state.tail<2>();
    const double damping_upper = parameters_.upper.viscous_friction;
    const double damping_lower = parameters_.lower.viscous_friction;

    // The motion obeys M(q) a = net(q, w). Differentiating gives M da = d(net) - dM a.
    const Matrix<2, 2> mass_inverse = massMatrix(difference).inverse();
    const Vector<2> centrifugal(sine * rates(1) * rates(1), -sine * rates(0) * rates(0));
    const Vector<2> gravity(gravity_(0) * std::sin(state(0)), gravity_(1) * std::sin(state(1)));
    const Vector<2> viscous(damping_upper * rates(0) - damping_lower * (rates(1) - rates(0)),
                            damping_lower * (rates(1) - rates(0)));
    const Vector<2> acceleration =
        mass_inverse * (Vector<2>(torque(0), 0.0) - viscous - centrifugal - gravity);

    // Slope with respect to the angle difference, from the centrifugal terms and the mass matrix.
    const Vector<2> by_difference(-cosine * rates(1) * rates(1) + sine * acceleration(1),
                                  cosine * rates(0) * rates(0) + sine * acceleration(0));
    Matrix<2, 2> by_angle;
    by_angle << by_difference, -by_difference;
    by_angle(0, 0) -= gravity_(0) * std::cos(state(0));
    by_angle(1, 1) -= gravity_(1) * std::cos(state(1));
    Matrix<2, 2> by_rate;
    by_rate << -damping_upper - damping_lower, damping_lower - 2.0 * sine * rates(1),  //
        damping_lower + 2.0 * sine * rates(0), -damping_lower;

    LinearModel<4, 1> linear;
    linear.a.setZero();
    linear.a.topRightCorner<2, 2>().setIdentity();
    linear.a.bottomLeftCorner<2, 2>() = mass_inverse * by_angle;
    linear.a.bottomRightCorner<2, 2>() = mass_inverse * by_rate;
    linear.b.setZero();
    linear.b.bottomRows<2>() = mass_inverse.col(0);
    return linear;
}

}  // namespace pendulum
