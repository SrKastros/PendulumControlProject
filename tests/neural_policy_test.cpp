#include "pendulum/neural_policy.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace pendulum {
namespace {

std::vector<PolicyExample> saturatedLine() {
    std::mt19937_64 generator(3);
    std::uniform_real_distribution<double> angle(-0.6, 0.6);
    std::uniform_real_distribution<double> rate(-5.0, 5.0);
    std::vector<PolicyExample> examples;
    for (int i = 0; i < 4000; ++i) {
        const Vector<4> error(angle(generator), angle(generator), rate(generator), rate(generator));
        const double torque = std::clamp(error.dot(Vector<4>(0.2, -0.8, 0.03, -0.06)), -0.3, 0.3);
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
    EXPECT_EQ(policy(Vector<4>::Zero())(0), 0.0);
    for (const double angle : {-3.0, -0.4, 0.1, 2.0}) {
        for (const double rate : {-300.0, -5.0, 1.0}) {
            const Vector<4> error(angle, -0.5 * angle, rate, 2.0 * rate);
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
    const Vector<4> error(0.3, 0.1, -1.0, 2.0);
    EXPECT_EQ(policy(error)(0), copy(error)(0));
}

TEST(NeuralPolicy, RejectsBadFilesAndWeights) {
    EXPECT_THROW(NeuralPolicy::load("no-such-file.json"), std::runtime_error);
    const std::string path = testing::TempDir() + "bad_policy.json";
    std::ofstream(path) << R"({"format": "pendulum-policy-4-32-32-1", "max_torque": 0.3,
                               "input": [[1, 2]]})";
    EXPECT_THROW(NeuralPolicy::load(path), std::runtime_error);
    std::remove(path.c_str());

    NeuralPolicy::Weights weights;
    weights.output(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(NeuralPolicy(weights, 0.3), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
