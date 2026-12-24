#include "pendulum/rig.hpp"

#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "validation.hpp"

namespace pendulum {

Rig loadRig(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open rig file " + path);
    }

    Rig rig{};
    double total_inertia = 0.0;
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        const auto number = [&json](const char* key) { return json.at(key).get<double>(); };
        rig.pendulum.mass = number("moving_mass");
        rig.pendulum.com_distance = number("pivot_to_com");
        rig.pendulum.com_inertia = number("inertia_about_com");
        rig.pendulum.rotor_inertia = number("rotor_inertia");
        rig.pendulum.viscous_friction = number("friction_viscous");
        rig.pendulum.coulomb_friction = number("friction_coulomb");
        rig.pendulum.gravity = number("gravity");
        rig.torque_limits.max << number("torque_limit");
        rig.velocity_limit = number("velocity_limit");
        total_inertia = number("total_inertia_about_pivot");
    } catch (const nlohmann::json::exception& error) {
        throw std::runtime_error("rig file " + path + ": " + error.what());
    }

    rig.torque_limits.validate();
    detail::requirePositive(rig.velocity_limit, "velocity_limit");
    const double inertia = SinglePendulum(rig.pendulum).inertia();
    if (!(std::abs(inertia - total_inertia) <= 1e-6 * inertia)) {
        throw std::runtime_error("rig file " + path +
                                 ": total_inertia_about_pivot does not match its parts");
    }
    return rig;
}

}  // namespace pendulum
