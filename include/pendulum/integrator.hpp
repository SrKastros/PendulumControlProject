/**
 * @file integrator.hpp
 * @brief Fixed-step fourth-order Runge-Kutta integration.
 */
#pragma once

#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief Advances a model by one classical Runge-Kutta step with the torque held constant.
 *
 * A fixed step keeps the cost and the error predictable. The global error falls with the fourth
 * power of the step, and the tests bound the energy drift at the step the simulator uses.
 *
 * @param model Any model with `derivative(state, input)`.
 * @param state State at the start of the step.
 * @param input Torque during the step [N m].
 * @param step  Step length [s].
 * @return State at the end of the step.
 */
template <typename Model>
typename Model::State rk4Step(const Model& model, const typename Model::State& state,
                              const typename Model::Input& input, double step) {
    using State = typename Model::State;
    const State k1 = model.derivative(state, input);
    const State k2 = model.derivative(state + 0.5 * step * k1, input);
    const State k3 = model.derivative(state + 0.5 * step * k2, input);
    const State k4 = model.derivative(state + step * k3, input);
    return state + step / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

}  // namespace pendulum
