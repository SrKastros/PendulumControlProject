#include "pendulum/hw/drive_config.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

#include "pendulum/types.hpp"

namespace pendulum::hw {
namespace {

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

EncoderMounting readMounting(const nlohmann::json& json) {
    EncoderMounting mounting;
    mounting.direction = json.at("direction").get<int>();
    require(mounting.direction == 1 || mounting.direction == -1, "direction must be 1 or -1");
    const auto& zero = json.at("zero_count");
    if (!zero.is_null()) {
        mounting.zero_count = zero.get<int>();
        require(mounting.zero_count >= 0 && mounting.zero_count < kCountsPerTurn,
                "zero_count must be between 0 and 16383");
    }
    return mounting;
}

}  // namespace

RigConfig loadRigConfig(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open drive file " + path);
    }
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        RigConfig config;
        const auto& drive = json.at("odrive");
        config.drive.interface = drive.at("can_interface").get<std::string>();
        const auto nodes = drive.at("node_ids").get<std::vector<int>>();
        require(nodes.size() == kMotors && nodes[0] != nodes[1], "node_ids needs two nodes");
        for (std::size_t i = 0; i < kMotors; ++i) {
            require(nodes[i] >= 0 && nodes[i] < 64, "node_ids must be between 0 and 63");
            config.drive.nodes.at(i) = static_cast<std::uint32_t>(nodes[i]);
        }

        const auto firmware = drive.at("firmware").get<std::string>();
        require(firmware == "0.5.1" || firmware == "0.5.6", "firmware must be 0.5.1 or 0.5.6");
        config.drive.firmware = firmware == "0.5.1" ? Firmware::V0_5_1 : Firmware::V0_5_6;

        const auto& encoders = json.at("motor_encoders");
        require(encoders.size() == kMotors, "motor_encoders needs two entries");
        config.calibrated = true;
        for (std::size_t i = 0; i < kMotors; ++i) {
            config.drive.mountings.at(i) = readMounting(encoders.at(i));
            config.calibrated = config.calibrated && !encoders.at(i).at("zero_count").is_null();
        }

        const auto& estop = json.at("stop_button");
        config.estop_chip = estop.at("gpio_chip").get<std::string>();
        config.estop_line = estop.at("gpio_line").get<unsigned>();
        config.estop_normally_closed = estop.at("normally_closed").get<bool>();

        const auto& limits = json.at("limits");
        config.bus_min = limits.at("bus_min_v").get<double>();
        config.bus_max = limits.at("bus_max_v").get<double>();
        require(config.bus_min > 0.0 && config.bus_min < config.bus_max,
                "bus_min_v must be positive and below bus_max_v");
        config.current_limit = limits.at("current_a").get<double>();
        require(config.current_limit > 0.0, "current_a must be positive");
        config.motion.speed = limits.at("motion_speed_rad_s").get<double>();
        config.motion.acceleration = limits.at("motion_acceleration_rad_s2").get<double>();
        require(config.motion.speed > 0.0 && config.motion.acceleration > 0.0,
                "motion limits must be positive");

        const auto& loops = json.at("drive_loops");
        config.drive_loops_allowed = loops.at("allowed_on_real_motors").get<bool>();
        const auto& axes = loops.at("axes");
        require(axes.size() == kMotors, "drive_loops needs two axes");
        for (std::size_t i = 0; i < kMotors; ++i) {
            AxisTuning& tuning = config.tuning.axes.at(i);
            tuning.position_gain = axes.at(i).at("pos_gain").get<double>();
            tuning.velocity_gain = axes.at(i).at("vel_gain").get<double>();
            tuning.integrator_gain = axes.at(i).at("vel_integrator_gain").get<double>();
            tuning.speed_limit = loops.at("vel_limit_turn_s").get<double>();
            require(tuning.position_gain >= 0.0 && tuning.velocity_gain > 0.0 &&
                        tuning.integrator_gain >= 0.0 && tuning.speed_limit > 0.0,
                    "drive gains must not be negative");
        }
        return config;
    } catch (const std::exception& error) {
        throw std::runtime_error("drive file " + path + ": " + error.what());
    }
}

Rig limitedRig(Rig rig, const RigConfig& config) {
    const double available = config.current_limit * rig.torque_constant * rig.gear_ratio;
    rig.torque_limits.max = rig.torque_limits.max.cwiseMin(available);
    return rig;
}

DriveTuning driveTuning(const Rig& rig, const RigConfig& config) {
    DriveTuning tuning = config.tuning;
    tuning.gear_ratio = rig.gear_ratio;
    tuning.torque_constant = rig.torque_constant;
    for (AxisTuning& axis : tuning.axes) {
        axis.torque_limit = config.current_limit * rig.torque_constant;
    }
    return tuning;
}

SafetyConfig safetyLimits(const Rig& rig, const RigConfig& config) {
    SafetyConfig limits;
    limits.torque_limit = limitedRig(rig, config).torque_limits.max.minCoeff();
    // Zero to full torque takes 10 ms on every rig.
    limits.torque_rate = 100.0 * limits.torque_limit;
    limits.gear_ratio = rig.gear_ratio;
    limits.link_speed = rig.velocity_limit;
    limits.bus_min = config.bus_min;
    limits.bus_max = config.bus_max;
    return limits;
}

}  // namespace pendulum::hw
