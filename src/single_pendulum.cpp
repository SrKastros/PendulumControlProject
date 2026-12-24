#include "pendulum/single_pendulum.hpp"

#include <cmath>
#include <stdexcept>

#include "validation.hpp"

namespace pendulum {

void SinglePendulumParameters::validate() const {
    detail::requirePositive(mass, "mass");
    detail::requirePositive(com_distance, "com_distance");
    detail::requireNonNegative(com_inertia, "com_inertia");
    detail::requireNonNegative(rotor_inertia, "rotor_inertia");
    detail::requireNonNegative(viscous_friction, "viscous_friction");
    detail::requireNonNegative(coulomb_friction, "coulomb_friction");
    detail::requirePositive(coulomb_speed, "coulomb_speed");
    detail::requireNonNegative(gravity, "gravity");
}

SinglePendulum::SinglePendulum(const SinglePendulumParameters& parameters)
    : parameters_(parameters),
      inertia_(parameters.com_inertia +
               parameters.mass * parameters.com_distance * parameters.com_distance +
               parameters.rotor_inertia),
      gravity_torque_(parameters.mass * parameters.gravity * parameters.com_distance) {
    parameters_.validate();
}

double SinglePendulum::frictionTorque(double rate) const {
    return parameters_.viscous_friction * rate +
           parameters_.coulomb_friction * std::tanh(rate / parameters_.coulomb_speed);
}

SinglePendulum::State SinglePendulum::derivative(const State& state, const Input& torque) const {
    const double rate = state(1);
    const double net = torque(0) - frictionTorque(rate) - gravity_torque_ * std::sin(state(0));
    return {rate, net / inertia_};
}

double SinglePendulum::energy(const State& state) const {
    return 0.5 * inertia_ * state(1) * state(1) + gravity_torque_ * (1.0 - std::cos(state(0)));
}

double SinglePendulum::power(const State& state, const Input& torque) const {
    return (torque(0) - frictionTorque(state(1))) * state(1);
}

Equilibrium<2, 1> SinglePendulum::equilibriumAt(double angle) const {
    return {State(angle, 0.0), Input(gravity_torque_ * std::sin(angle))};
}

LinearModel<2, 1> SinglePendulum::linearize(const Equilibrium<2, 1>& point) const {
    LinearModel<2, 1> linear;
    linear.a << 0.0, 1.0,  //
        -gravity_torque_ * std::cos(point.state(0)) / inertia_,
        -parameters_.viscous_friction / inertia_;
    linear.b << 0.0, 1.0 / inertia_;
    return linear;
}

}  // namespace pendulum
