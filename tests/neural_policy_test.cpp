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

const Vector<2> kLimit(0.3, 0.2);

/// A linear law whose gain changes with the pose, cut off at the limits.
std::vector<PolicyExample> saturatedLaw() {
    std::mt19937_64 generator(3);
    std::uniform_real_distribution<double> angle(-0.3, 0.3);
    std::uniform_real_distribution<double> rate(-4.0, 4.0);
    std::uniform_real_distribution<double> turn(-kPi, kPi);
    std::vector<PolicyExample> examples;
    for (int i = 0; i < 6000; ++i) {
        const Vector<4> error(angle(generator), angle(generator), rate(generator), rate(generator));
        const Vector<2> pose(turn(generator), turn(generator));
        const double coupling = 0.3 * std::cos(pose(0) - pose(1));
        const Vector<2> wanted(-error(0) - 0.05 * error(2) - coupling * error(1),
                               -0.6 * error(1) - 0.03 * error(3) - coupling * error(0));
        examples.push_back({error, pose, wanted.cwiseMax(-kLimit).cwiseMin(kLimit)});
    }
    return examples;
}

TEST(NeuralPolicy, LearnsALawThatDependsOnThePose) {
    const auto examples = saturatedLaw();
    TrainingOptions options;
    options.epochs = 40;
    const NeuralPolicy policy = trainPolicy(examples, kLimit, options);
    // The law itself has a root mean square of about 0.17 and 0.12 N m.
    EXPECT_LT(policyError(policy, examples).maxCoeff(), 0.015);
}

TEST(NeuralPolicy, IsOddAndStaysWithinItsLimit) {
    const NeuralPolicy policy = NeuralPolicy::load(PENDULUM_SHIPPED_POLICY_FILE);
    const Vector<2> pose(2.0, -1.0);
    EXPECT_EQ(policy(Vector<4>::Zero(), pose), Vector<2>::Zero().eval());
    for (const double angle : {-3.0, -0.4, 0.1, 2.0}) {
        for (const double rate : {-300.0, -5.0, 1.0}) {
            const Vector<4> error(angle, -0.5 * angle, rate, 2.0 * rate);
            const Vector<2> correction = policy(error, pose);
            EXPECT_LT((correction + policy(-error, pose)).norm(), 1e-15);
            EXPECT_TRUE((correction.cwiseAbs().array() <= policy.maxCorrection().array()).all());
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
    const Vector<2> pose(0.7, -2.0);
    EXPECT_EQ(policy(error, pose), copy(error, pose));
}

TEST(NeuralPolicy, RejectsBadFilesAndWeights) {
    EXPECT_THROW(NeuralPolicy::load("no-such-file.json"), std::runtime_error);
    const std::string path = testing::TempDir() + "bad_policy.json";
    std::ofstream(path) << R"({"format": "pendulum-tracking-policy-8-32-32-2",
                               "max_correction": [0.3, 0.3], "input": [[1, 2]]})";
    EXPECT_THROW(NeuralPolicy::load(path), std::runtime_error);
    std::remove(path.c_str());

    NeuralPolicy::Weights weights;
    weights.output(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(NeuralPolicy(weights, kLimit), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
