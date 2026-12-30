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
    // Until the first command arrives, the drives hold the start.
    JointCommand hold;
    hold.mode = controller.mode();
    hold.position = initial.head<2>();
    std::deque<JointCommand> pending(static_cast<std::size_t>(options.delay_periods), hold);
    DriveStage stage(options.drive);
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
        const JointCommand command = pending.front();
        pending.pop_front();
        const Vector<4> start = state;
        const Vector<2> outside =
            options.disturbance ? options.disturbance(time) : Vector<2>(Vector<2>::Zero());
        for (int j = 0; j < options.substeps; ++j) {
            torque = options.limits.clamp(stage.torque(command, state, step));
            state = rk4Step(model, state, Vector<2>(torque + outside), step);
        }
        samples.push_back({time, start, reference, torque});
        generator.step();
    }
    samples.push_back({periods * options.period, state, generator.reference(), torque});
    return samples;
}

}  // namespace pendulum
