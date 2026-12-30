#include "pendulum/tour.hpp"

namespace pendulum {

const std::vector<TourStep>& tour() {
    static const std::vector<TourStep> steps = {
        {0.5, 0, false, kPi},       {0.5, 1, false, kPi},        // Both up.
        {2.5, 1, false, 0.0},                                    // Folded.
        {4.5, 0, false, kPi / 2.0}, {4.5, 1, false, kPi / 2.0},  // Level, to one side.
        {6.5, 0, true, 5.0},        {6.5, 1, true, -5.0},        // Endless, opposite ways.
        {10.5, 0, false, 0.0},      {10.5, 1, false, 0.0},       // Hanging.
    };
    return steps;
}

void followTour(double time, double period, ReferenceGenerator& generator) {
    for (const TourStep& step : tour()) {
        if (step.time > time - 0.5 * period && step.time <= time + 0.5 * period) {
            if (step.spin) {
                generator.spin(step.link, step.value);
            } else {
                generator.moveTo(step.link, step.value);
            }
        }
    }
}

}  // namespace pendulum
