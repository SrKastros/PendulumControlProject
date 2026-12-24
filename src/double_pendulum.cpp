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
    damping_ << up.viscous_friction + low.viscous_friction, -low.viscous_friction,  //
        -low.viscous_friction, low.viscous_friction;
    input_map_ << 1.0, -1.0,  //
        0.0, 1.0;
}

Matrix<2, 2> DoublePendulum::massMatrix(double upper_angle, double lower_angle) const {
    const double off_diagonal = coupling_ * std::cos(upper_angle - lower_angle);
    Matrix<2, 2> mass;
    mass << inertia_upper_, off_diagonal,  //
        off_diagonal, inertia_lower_;
    return mass;
}

DoublePendulum::State DoublePendulum::derivative(const State& state, const Input& torque) const {
    const Vector<2> rates = state.tail<2>();
    const double sine = std::sin(state(0) - state(1));
    const Vector<2> centrifugal(coupling_ * sine * rates(1) * rates(1),
                                -coupling_ * sine * rates(0) * rates(0));
    const Vector<2> gravity(gravity_(0) * std::sin(state(0)), gravity_(1) * std::sin(state(1)));
    const Vector<2> net = input_map_ * torque - damping_ * rates - centrifugal - gravity;

    State result;
    result << rates, massMatrix(state(0), state(1)).inverse() * net;
    return result;
}

double DoublePendulum::energy(const State& state) const {
    const Vector<2> rates = state.tail<2>();
    const double kinetic = 0.5 * rates.dot(massMatrix(state(0), state(1)) * rates);
    const double potential =
        gravity_(0) * (1.0 - std::cos(state(0))) + gravity_(1) * (1.0 - std::cos(state(1)));
    return kinetic + potential;
}

double DoublePendulum::power(const State& state, const Input& torque) const {
    const Vector<2> rates = state.tail<2>();
    return rates.dot(input_map_ * torque - damping_ * rates);
}

Equilibrium<4, 2> DoublePendulum::equilibriumAt(double upper_angle, double lower_angle) const {
    const double upper_load = gravity_(0) * std::sin(upper_angle);
    const double lower_load = gravity_(1) * std::sin(lower_angle);
    // The first motor also carries the reaction of the second one.
    return {State(upper_angle, lower_angle, 0.0, 0.0), Input(upper_load + lower_load, lower_load)};
}

LinearModel<4, 2> DoublePendulum::linearize(const Equilibrium<4, 2>& point) const {
    const Matrix<2, 2> mass_inverse = massMatrix(point.state(0), point.state(1)).inverse();
    const Vector<2> stiffness(gravity_(0) * std::cos(point.state(0)),
                              gravity_(1) * std::cos(point.state(1)));

    LinearModel<4, 2> linear;
    linear.a.setZero();
    linear.a.topRightCorner<2, 2>().setIdentity();
    linear.a.bottomLeftCorner<2, 2>() = -mass_inverse * stiffness.asDiagonal();
    linear.a.bottomRightCorner<2, 2>() = -mass_inverse * damping_;
    linear.b.setZero();
    linear.b.bottomRows<2>() = mass_inverse * input_map_;
    return linear;
}

}  // namespace pendulum
