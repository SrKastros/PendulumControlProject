/**
 * @file rig.hpp
 * @brief Loads the parameters of the pendulum from the file the 3D model generates.
 */
#pragma once

#include <string>

#include "pendulum/double_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// The double pendulum and the limits of its motor and cables.
struct Rig {
    DoublePendulumParameters pendulum;  ///< Physical parameters, with the rotor in the upper link.
    double lower_length;                ///< Elbow to the end of the lower link [m].
    TorqueLimits<1> torque_limits;      ///< Largest motor torque [N m].
    double velocity_limit;              ///< Largest allowed speed of the shoulder [rad/s].
    double shoulder_travel;             ///< Turn from hanging that the cables allow [rad].
};

/**
 * @brief Reads a rig from a JSON file such as hardware/generated/plant_parameters.json.
 *
 * The rotor of the motor turns with the upper link, so its inertia is added to that link.
 *
 * @throws std::runtime_error if the file cannot be read or a value is missing.
 * @throws std::invalid_argument if a value is not physical.
 */
Rig loadRig(const std::string& path);

}  // namespace pendulum
