/**
 * @file simulation.hpp
 * @brief Closed-loop simulation with sampled control.
 */
#pragma once

#include <functional>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/drive_law.hpp"
#include "pendulum/reference_generator.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// Settings of a closed-loop simulation.
struct SimulationOptions {
    double duration = 5.0;                  ///< Simulated time [s].
    double period = kControlPeriodSeconds;  ///< Control period [s].
    int substeps = 8;                       ///< Integration steps per control period.
    int delay_periods = 0;   ///< Whole periods between computing a command and applying it.
    TorqueLimits<2> limits;  ///< Limits of the simulated drives, at the links.
    MotionLimits motion;     ///< Limits of the planned motion.
    DriveTuning drive;       ///< Control law inside the simulated drives.

    /// Extra torque on the links as a function of time [N m]; none if empty.
    std::function<Vector<2>(double)> disturbance;

    /// Called at the start of each period; may give the generator new targets. None if empty.
    std::function<void(double, ReferenceGenerator&)> script;
};

/// One control period of a simulation.
struct Sample {
    double time;          ///< Start of the period [s].
    Vector<4> state;      ///< True state at that time.
    Reference reference;  ///< Where the links should have been.
    Vector<2> torque;     ///< Drive torques at the end of the period [N m].
};

/**
 * @brief Runs a controller against a model.
 *
 * The simulated drives enforce their own limits, so a controller that ignores them gains nothing.
 *
 * @return One sample per control period, plus the final state with the last torque.
 * @throws std::invalid_argument if an option is out of range.
 */
std::vector<Sample> simulate(const DoublePendulum& model, Controller& controller,
                             const Vector<4>& initial, const SimulationOptions& options);

}  // namespace pendulum
