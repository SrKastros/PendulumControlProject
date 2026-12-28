/**
 * @file tour.hpp
 * @brief A fixed sequence of motions that visits every kind of work the arm can do.
 */
#pragma once

#include <vector>

#include "pendulum/reference_generator.hpp"

namespace pendulum {

/// One order of the tour.
struct TourStep {
    double time;   ///< When to give it [s].
    int link;      ///< 0 for the upper link, 1 for the lower one.
    bool spin;     ///< Turn without end instead of going to an angle.
    double value;  ///< Angle from hanging [rad], or speed [rad/s].
};

/// Length of the tour, with a second of rest at the end [s].
inline constexpr double kTourLength = 14.0;

/**
 * @brief The orders, by time.
 *
 * Both links up, folded, stretched out level, where gravity pulls hardest, then both turning
 * without end in opposite directions, and back to hanging. The simulation, the MuJoCo check and the
 * headless run of the rig program all use it.
 */
const std::vector<TourStep>& tour();

/**
 * @brief Gives the orders that are due in one period.
 * @param time      Start of the period [s].
 * @param period    Length of the period [s].
 * @param generator Receives the orders.
 */
void followTour(double time, double period, ReferenceGenerator& generator);

}  // namespace pendulum
