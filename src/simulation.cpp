#include "pendulum/simulation.hpp"

#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>

#include "pendulum/integrator.hpp"

namespace pendulum {

std::vector<Sample> simulate(const DoublePendulum& model, Controller& controller,
                             const Vector<4>& initial, const SimulationOptions& options) {
    options.limits.validate();
    if (!(options.duration > 0.0) || !(options.period > 0.0) || options.substeps < 1 ||
        options.delay_periods < 0) {
        throw std::invalid_argument("simulation options out of range");
    }

    const auto periods = static_cast<int>(std::lround(options.duration / options.period));
    const double step = options.period / options.substeps;
    std::deque<Vector<2>> pending(static_cast<std::size_t>(options.delay_periods),
                                  Vector<2>::Zero());
    std::vector<Sample> samples;
    samples.reserve(static_cast<std::size_t>(periods) + 1);

    ReferenceGenerator generator(options.period, options.motion);
    generator.reset(initial);
    Vector<4> state = initial;
    Vector<2> torque = Vector<2>::Zero();
    controller.reset();
    for (int i = 0; i < periods; ++i) {
        const double time = i * options.period;
        if (options.script) {
            options.script(time, generator);
        }
        const Reference reference = generator.reference();
        pending.emplace_back(controller.compute(state, reference));
        torque = options.limits.clamp(pending.front());
        pending.pop_front();
        samples.push_back({time, state, reference, torque});

        const Vector<2> total =
            options.disturbance ? Vector<2>(torque + options.disturbance(time)) : torque;
        for (int j = 0; j < options.substeps; ++j) {
            state = rk4Step(model, state, total, step);
        }
        generator.step();
    }
    samples.push_back({periods * options.period, state, generator.reference(), torque});
    return samples;
}

}  // namespace pendulum
