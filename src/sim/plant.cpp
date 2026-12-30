#include "pendulum/sim/plant.hpp"

#include "pendulum/integrator.hpp"

namespace pendulum::sim {

void EquationPlant::step(const Vector<2>& torque, double step) {
    state_ = rk4Step(model_, state_, torque, step);
}

}  // namespace pendulum::sim
