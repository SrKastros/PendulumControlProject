/**
 * @file drive_config.hpp
 * @brief Loads the wiring, calibration and limits of the real rig.
 */
#pragma once

#include <optional>
#include <string>

#include "pendulum/hw/linux_drivers.hpp"
#include "pendulum/hw/safety_supervisor.hpp"
#include "pendulum/rig.hpp"

namespace pendulum::hw {

/// Second encoder, on the arm.
struct ArmEncoderConfig {
    std::string device;        ///< SPI device such as /dev/spidev0.0.
    EncoderMounting mounting;  ///< Zero and direction.
};

/// Everything in config/drive.json.
struct RigConfig {
    CanDriveConfig drive;                         ///< ODrive connection.
    bool calibrated = false;                      ///< False while the motor zero is not measured.
    std::string estop_chip;                       ///< GPIO chip of the stop button.
    unsigned estop_line = 0;                      ///< GPIO line of the stop button.
    std::optional<ArmEncoderConfig> arm_encoder;  ///< Empty with one encoder.
    double balance_window = 0.0;                  ///< Allowed angle either side of upright [rad].
    double bus_min = 0.0;                         ///< Lowest bus voltage [V].
    double bus_max = 0.0;                         ///< Highest bus voltage [V].
};

/**
 * @brief Reads the file.
 * @throws std::runtime_error if it cannot be read, a value is missing or a value is not valid.
 */
RigConfig loadRigConfig(const std::string& path);

/// Which angles the supervisor allows.
enum class Window : std::uint8_t {
    Balance,  ///< Near upright only: a hand lifts the arm before arming.
    Full      ///< One full turn either way from hanging, for swinging up.
};

/// Limits of the supervisor, from the generated rig file and the drive file.
SafetyConfig safetyLimits(const Rig& rig, const RigConfig& config, Window window);

}  // namespace pendulum::hw
