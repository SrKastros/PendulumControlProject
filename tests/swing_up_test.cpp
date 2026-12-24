#include "pendulum/swing_up.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

#include "pendulum/controllers.hpp"
#include "pendulum/simulation.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

/// Test rig with a motor that is too weak to lift the link directly.
Rig weakRig(double torque) {
    Rig rig = loadRig(PENDULUM_RIG_FILE);
    rig.torque_limits.max << torque;
    return rig;
}

double finalError(const Rig& rig, const std::string& name, const Vector<2>& start,
                  double share = 0.4) {
    ControllerOptions options;
    options.swing_share = share;
    const auto controller = makeController(name, rig, options);
    SimulationOptions<2, 1> simulation;
    simulation.duration = 10.0;
    simulation.limits = rig.torque_limits;
    const auto samples = simulate(SinglePendulum(rig.pendulum), *controller, start, simulation);
    return std::abs(wrapAngle(samples.back().state(0) - kPi));
}

TEST(SwingUp, LiftsALinkThatTheMotorCannotLiftDirectly) {
    const Rig rig = weakRig(0.10);
    ASSERT_LT(0.10, SinglePendulum(rig.pendulum).gravityTorque());
    EXPECT_GT(finalError(rig, "mpc", {0.0, 0.0}), 1.0);
    EXPECT_LT(finalError(rig, "swingup", {0.0, 0.0}, 1.0), 0.01);
}

TEST(SwingUp, WorksFromAnyStart) {
    const Rig rig = weakRig(0.30);
    for (const double angle : {-3.0, -1.5, 0.0, 1.5, 3.0}) {
        for (const double rate : {-12.0, 0.0, 12.0}) {
            EXPECT_LT(finalError(rig, "swingup", {angle, rate}), 0.01) << angle << ", " << rate;
        }
    }
}

TEST(SwingUp, RejectsATorqueThatFrictionAbsorbs) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const SinglePendulum model(rig.pendulum);
    EXPECT_THROW(SwingUpController(model, makeMpc(rig, 0.002), rig.pendulum.coulomb_friction,
                                   rig.torque_limits),
                 std::invalid_argument);
    EXPECT_THROW(SwingUpController(model, nullptr, 0.1, rig.torque_limits), std::invalid_argument);
}

TEST(Controllers, RejectAnUnknownName) {
    EXPECT_THROW(makeController("lqr", loadRig(PENDULUM_RIG_FILE), {}), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
