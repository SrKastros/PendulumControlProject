/**
 * @file drive_config.hpp
 * @brief Loads the wiring, calibration and limits of the real rig.
 */
#pragma once

#include <string>

#include "pendulum/drive_law.hpp"
#include "pendulum/hw/can_drive.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/reference_generator.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::hw {

/// Everything in config/drive.json.
struct RigConfig {
    CanDriveConfig drive;                ///< ODrive connection and both encoders.
    bool calibrated = false;             ///< False while an encoder zero is not measured.
    std::string estop_chip;              ///< GPIO chip of the stop button.
    unsigned estop_line = 0;             ///< GPIO line of the stop button.
    bool estop_normally_closed = false;  ///< Kind of the contact on that line.
    double bus_min = 0.0;                ///< Lowest bus voltage [V].
    double bus_max = 0.0;                ///< Highest bus voltage [V].
    double current_limit = 0.0;          ///< Current limit set in the drive [A].
    MotionLimits motion;                 ///< Limits of planned motions.
    DriveTuning tuning;                  ///< Gains and speed limit set in the drive. The values
                                         ///< of the motors are filled in by driveTuning().
    bool drive_loops_allowed = false;    ///< Velocity and position mode may run on real motors.
};

/**
 * @brief Reads the file.
 * @throws std::runtime_error if it cannot be read, a value is missing or a value is not valid.
 */
RigConfig loadRigConfig(const std::string& path);

/**
 * @brief Limits of the supervisor, from the generated rig file and the drive file.
 *
 * The torque limit is the smaller of the rig's and what the motors give at the current limit.
 */
SafetyConfig safetyLimits(const Rig& rig, const RigConfig& config);

/// Complete control law of the drive: gains of the drive file, belts and motors of the rig.
DriveTuning driveTuning(const Rig& rig, const RigConfig& config);

/// The rig with its torque limit lowered to the drive's current limit, for the controllers.
Rig limitedRig(Rig rig, const RigConfig& config);

}  // namespace pendulum::hw
