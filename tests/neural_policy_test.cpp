#include "pendulum/neural_policy.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/simulation.hpp"
#include "test_models.hpp"

namespace pendulum {
namespace {

std::vector<PolicyExample> saturatedLine() {
    std::mt19937_64 generator(3);
    std::uniform_real_distribution<double> angle(-3.0, 3.0);
    std::uniform_real_distribution<double> rate(-10.0, 10.0);
    std::vector<PolicyExample> examples;
    for (int i = 0; i < 4000; ++i) {
        const Vector<2> error(angle(generator), rate(generator));
        const double torque = std::clamp(-0.3 * error(0) - 0.03 * error(1), -0.3, 0.3);
        examples.push_back({error, torque});
    }
    return examples;
}

TEST(NeuralPolicy, LearnsASaturatedLinearLaw) {
    const auto examples = saturatedLine();
    TrainingOptions options;
    options.epochs = 30;
    const NeuralPolicy policy = trainPolicy(examples, 0.3, options);
    // The law itself has a root mean square of about 0.2 N m.
    EXPECT_LT(policyError(policy, examples), 0.01);
}

TEST(NeuralPolicy, IsOddAndStaysWithinItsLimit) {
    const NeuralPolicy policy = NeuralPolicy::load(PENDULUM_SHIPPED_POLICY_FILE);
    EXPECT_EQ(policy(Vector<2>::Zero())(0), 0.0);
    for (const double angle : {-3.0, -0.4, 0.1, 2.0}) {
        for (const double rate : {-300.0, -5.0, 1.0}) {
            const Vector<2> error(angle, rate);
            EXPECT_DOUBLE_EQ(policy(error)(0), -policy(-error)(0));
            EXPECT_LE(std::abs(policy(error)(0)), policy.maxTorque());
        }
    }
}

TEST(NeuralPolicy, SavesAndLoadsTheSameNetwork) {
    const NeuralPolicy policy = NeuralPolicy::load(PENDULUM_SHIPPED_POLICY_FILE);
    const std::string path = testing::TempDir() + "policy_copy.json";
    policy.save(path);
    const NeuralPolicy copy = NeuralPolicy::load(path);
    std::remove(path.c_str());
    const Vector<2> error(0.3, -1.0);
    EXPECT_EQ(policy(error)(0), copy(error)(0));
}

TEST(NeuralPolicy, RejectsBadFilesAndWeights) {
    EXPECT_THROW(NeuralPolicy::load("no-such-file.json"), std::runtime_error);
    const std::string path = testing::TempDir() + "bad_policy.json";
    std::ofstream(path) << R"({"format": "pendulum-policy-2-32-32-1", "max_torque": 0.3,
                               "input": [[1, 2]]})";
    EXPECT_THROW(NeuralPolicy::load(path), std::runtime_error);
    std::remove(path.c_str());

    NeuralPolicy::Weights weights;
    weights.output(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(NeuralPolicy(weights, 0.3), std::invalid_argument);
}

/// The shipped network on rigs that differ from the one it was trained for.
TEST(NeuralPolicy, BalancesFromEveryAngleWithModelError) {
    const Rig rig = loadRig(PENDULUM_SHIPPED_RIG_FILE);
    ControllerOptions options;
    options.policy_file = PENDULUM_SHIPPED_POLICY_FILE;
    const auto controller = makeController("neural", rig, options);
    for (const double mass : {0.85, 1.0, 1.1}) {
        SinglePendulumParameters actual = rig.pendulum;
        actual.mass *= mass;
        actual.com_inertia *= mass;
        const SinglePendulum model(actual);
        for (int degrees = -175; degrees <= 175; degrees += 25) {
            SimulationOptions<2, 1> simulation;
            simulation.limits = rig.torque_limits;
            simulation.delay_periods = 1;
            const auto samples =
                simulate(model, *controller, {kPi + degrees * kPi / 180.0, 0.0}, simulation);
            EXPECT_LT(std::abs(wrapAngle(samples.back().state(0) - kPi)), 0.02)
                << "mass " << mass << ", start " << degrees;
        }
    }
}

}  // namespace
}  // namespace pendulum
