/**
 * @file rig.hpp
 * @brief Loads the parameters of the pendulum from the file the 3D model generates.
 */
#pragma once

#include <string>

#include "pendulum/double_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// The double pendulum and the limits of its drives.
struct Rig {
    DoublePendulumParameters pendulum;  ///< Physical parameters, rotors and pulleys included.
    double lower_length;                ///< Elbow to the end of the lower link [m].
    double gear_ratio;                  ///< Motor turns per turn of its link.
    double torque_constant;             ///< Of both motors [N m/A].
    TorqueLimits<2> torque_limits;      ///< Largest torque of each drive, at its link [N m].
    double velocity_limit;              ///< Largest allowed speed of either link [rad/s].
};

/**
 * @brief Reads a rig from a JSON file such as hardware/generated/plant_parameters.json.
 * @throws std::runtime_error if the file cannot be read or a value is missing.
 * @throws std::invalid_argument if a value is not physical.
 */
Rig loadRig(const std::string& path);

}  // namespace pendulum
