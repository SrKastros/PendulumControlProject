#include "pendulum/hw/drive_config.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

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
        require(mounting.zero_count >= 0 && mounting.zero_count < as5048a::kCountsPerTurn,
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
        const int node = drive.at("node_id").get<int>();
        require(node >= 0 && node < 64, "node_id must be between 0 and 63");
        config.drive.node = static_cast<std::uint32_t>(node);

        const auto firmware = drive.at("firmware").get<std::string>();
        require(firmware == "0.5.1" || firmware == "0.5.6", "firmware must be 0.5.1 or 0.5.6");
        config.drive.firmware = firmware == "0.5.1" ? Firmware::V0_5_1 : Firmware::V0_5_6;

        const auto& encoder = json.at("motor_encoder");
        config.drive.mounting = readMounting(encoder);
        config.calibrated = !encoder.at("zero_count").is_null();

        const auto& arm = json.at("arm_encoder");
        if (!arm.is_null()) {
            config.arm_encoder =
                ArmEncoderConfig{arm.at("spi_device").get<std::string>(), readMounting(arm)};
            config.calibrated = config.calibrated && !arm.at("zero_count").is_null();
        }

        const auto& estop = json.at("stop_button");
        config.estop_chip = estop.at("gpio_chip").get<std::string>();
        config.estop_line = estop.at("gpio_line").get<unsigned>();

        const auto& limits = json.at("limits");
        const auto degrees = limits.at("balance_window_deg").get<double>();
        require(degrees > 0.0 && degrees <= 90.0, "balance_window_deg must be between 0 and 90");
        config.balance_window = degrees * kPi / 180.0;
        config.bus_min = limits.at("bus_min_v").get<double>();
        config.bus_max = limits.at("bus_max_v").get<double>();
        require(config.bus_min > 0.0 && config.bus_min < config.bus_max,
                "bus_min_v must be positive and below bus_max_v");
        return config;
    } catch (const std::exception& error) {
        throw std::runtime_error("drive file " + path + ": " + error.what());
    }
}

SafetyConfig safetyLimits(const Rig& rig, const RigConfig& config, Window window) {
    SafetyConfig limits;
    limits.has_arm_encoder = config.arm_encoder.has_value();
    limits.torque_limit = rig.torque_limits.max(0);
    // Zero to full torque takes 10 ms on every rig.
    limits.torque_rate = 100.0 * limits.torque_limit;
    limits.speed_limit = rig.velocity_limit;
    limits.bus_min = config.bus_min;
    limits.bus_max = config.bus_max;
    if (window == Window::Balance) {
        limits.angle_min = kPi - config.balance_window;
        limits.angle_max = kPi + config.balance_window;
    } else {
        limits.angle_min = -2.0 * kPi;
        limits.angle_max = 2.0 * kPi;
    }
    return limits;
}

}  // namespace pendulum::hw
