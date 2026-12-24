/**
 * @file simulation.hpp
 * @brief Closed-loop simulation with sampled control.
 */
#pragma once

#include <cmath>
#include <deque>
#include <functional>
#include <stdexcept>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/integrator.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// Settings of a closed-loop simulation.
template <int NX, int NU>
struct SimulationOptions {
    double duration = 5.0;    ///< Simulated time [s].
    double period = 0.002;    ///< Control period [s].
    int substeps = 4;         ///< Integration steps per control period.
    int delay_periods = 0;    ///< Whole periods between computing a torque and applying it.
    TorqueLimits<NU> limits;  ///< Limits of the simulated motors.

    /// Extra torque on the motors as a function of time [N m]; none if empty.
    std::function<Vector<NU>(double)> disturbance;

    /// Turns the true state into what the controller sees; exact if empty.
    std::function<Vector<NX>(const Vector<NX>&)> sensor;
};

/// One control period of a simulation.
template <int NX, int NU>
struct Sample {
    double time;        ///< Start of the period [s].
    Vector<NX> state;   ///< True state at that time.
    Vector<NU> torque;  ///< Motor torque applied during the period [N m].
};

/**
 * @brief Runs a controller against a model.
 *
 * The simulated motors enforce their own limits, so a controller that ignores them gains nothing.
 *
 * @return One sample per control period, plus the final state with the last torque.
 * @throws std::invalid_argument if an option is out of range.
 */
template <typename Model>
std::vector<Sample<Model::kStates, Model::kInputs>> simulate(
    const Model& model, Controller<Model::kStates, Model::kInputs>& controller,
    const typename Model::State& initial,
    const SimulationOptions<Model::kStates, Model::kInputs>& options) {
    using Input = typename Model::Input;
    options.limits.validate();
    if (!(options.duration > 0.0) || !(options.period > 0.0) || options.substeps < 1 ||
        options.delay_periods < 0) {
        throw std::invalid_argument("simulation options out of range");
    }

    const auto periods = static_cast<int>(std::lround(options.duration / options.period));
    const double step = options.period / options.substeps;
    std::deque<Input> pending(static_cast<std::size_t>(options.delay_periods), Input::Zero());
    std::vector<Sample<Model::kStates, Model::kInputs>> samples;
    samples.reserve(static_cast<std::size_t>(periods) + 1);

    typename Model::State state = initial;
    Input torque = Input::Zero();
    controller.reset();
    for (int i = 0; i < periods; ++i) {
        const double time = i * options.period;
        pending.push_back(controller.compute(options.sensor ? options.sensor(state) : state));
        torque = options.limits.clamp(pending.front());
        pending.pop_front();
        samples.push_back({time, state, torque});

        const Input total =
            options.disturbance ? Input(torque + options.disturbance(time)) : torque;
        for (int j = 0; j < options.substeps; ++j) {
            state = rk4Step(model, state, total, step);
        }
    }
    samples.push_back({periods * options.period, state, torque});
    return samples;
}

}  // namespace pendulum
