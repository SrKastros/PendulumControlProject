#include "pendulum/rig.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "validation.hpp"

namespace pendulum {
namespace {

LinkParameters readLink(const nlohmann::json& json) {
    const auto number = [&json](const char* key) { return json.at(key).get<double>(); };
    LinkParameters link{};
    link.mass = number("mass");
    link.com_distance = number("joint_to_com");
    link.com_inertia = number("inertia_about_com");
    link.drive_inertia = number("drive_inertia");
    link.viscous_friction = number("friction_viscous");
    link.coulomb_friction = number("friction_coulomb");
    return link;
}

}  // namespace

Rig loadRig(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open rig file " + path);
    }

    Rig rig{};
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        const auto number = [&json](const char* key) { return json.at(key).get<double>(); };
        rig.pendulum.upper = readLink(json.at("upper"));
        rig.pendulum.lower = readLink(json.at("lower"));
        rig.pendulum.upper_length = number("upper_length");
        rig.pendulum.gravity = number("gravity");
        rig.lower_length = number("lower_length");
        rig.gear_ratio = number("gear_ratio");
        rig.torque_constant = json.at("motor").at("torque_constant").get<double>();
        rig.torque_limits.max.setConstant(number("torque_limit"));
        rig.velocity_limit = number("velocity_limit");
    } catch (const nlohmann::json::exception& error) {
        throw std::runtime_error("rig file " + path + ": " + error.what());
    }

    rig.pendulum.validate();
    rig.torque_limits.validate();
    detail::requirePositive(rig.lower_length, "lower_length");
    detail::requirePositive(rig.velocity_limit, "velocity_limit");
    detail::requirePositive(rig.gear_ratio, "gear_ratio");
    detail::requirePositive(rig.torque_constant, "torque_constant");
    return rig;
}

}  // namespace pendulum
