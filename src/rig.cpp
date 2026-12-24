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
        rig.pendulum.upper.com_inertia += number("rotor_inertia");
        rig.pendulum.upper_length = number("upper_length");
        rig.pendulum.gravity = number("gravity");
        rig.lower_length = number("lower_length");
        rig.torque_limits.max << number("torque_limit");
        rig.velocity_limit = number("velocity_limit");
        rig.shoulder_travel = number("shoulder_travel_deg") * kPi / 180.0;
    } catch (const nlohmann::json::exception& error) {
        throw std::runtime_error("rig file " + path + ": " + error.what());
    }

    rig.pendulum.validate();
    rig.torque_limits.validate();
    detail::requirePositive(rig.lower_length, "lower_length");
    detail::requirePositive(rig.velocity_limit, "velocity_limit");
    if (!(rig.shoulder_travel > kPi)) {
        throw std::invalid_argument("shoulder_travel_deg must exceed 180 to reach upright");
    }
    return rig;
}

}  // namespace pendulum
