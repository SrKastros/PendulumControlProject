/**
 * @file rig.hpp
 * @brief Loads the parameters of the real pendulum from the file the 3D model generates.
 */
#pragma once

#include <string>

#include "pendulum/single_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// The single pendulum and the limits of its motor.
struct Rig {
    SinglePendulumParameters pendulum;  ///< Physical parameters.
    TorqueLimits<1> torque_limits;      ///< Largest motor torque [N m].
    double velocity_limit;              ///< Largest allowed speed [rad/s].
};

/**
 * @brief Reads a rig from a JSON file such as config/plant_parameters.json.
 *
 * The file also lists the total inertia about the pivot. It is compared with the sum of the parts,
 * which catches a rotor inertia that was left out or counted twice.
 *
 * @throws std::runtime_error if the file cannot be read or a value is missing, or if the inertias
 *         disagree.
 * @throws std::invalid_argument if a value is not physical.
 */
Rig loadRig(const std::string& path);

}  // namespace pendulum
