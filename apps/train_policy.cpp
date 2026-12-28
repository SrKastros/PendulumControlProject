/**
 * @file train_policy.cpp
 * @brief Trains the neural network to imitate the MPC.
 *
 * Both motors sit on the joints they control, so an error never leads the links far from where the
 * expert was asked. Random errors at random poses therefore cover everything the network meets.
 */
#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/neural_policy.hpp"

namespace {

using namespace pendulum;

constexpr int kTraining = 120000;
constexpr int kChecks = 10000;

/// Asks the MPC what it would do. It starts from nothing each time, so one state gives one torque.
class Expert {
  public:
    explicit Expert(const Rig& rig)
        : model_(rig.pendulum),
          limits_(rig.torque_limits),
          mpc_(model_, trackingCost(model_, limits_, kTrackingBandwidth)) {}

    PolicyExample label(const Vector<4>& error, const Reference& reference) {
        TrackingProblem problem;
        problem.error = error;
        problem.reference = reference;
        problem.feedforward = model_.inverse(reference);
        problem.lower = -limits_.max - problem.feedforward;
        problem.upper = limits_.max - problem.feedforward;
        mpc_.reset();
        return {error, reference.angle, mpc_.correction(problem)};
    }

  private:
    DoublePendulum model_;
    TorqueLimits<2> limits_;
    MpcLaw mpc_;
};

std::vector<PolicyExample> examples(Expert& expert, int count, std::mt19937_64& generator) {
    std::uniform_real_distribution<double> angle(-kPi, kPi);
    std::normal_distribution<double> normal;
    std::vector<PolicyExample> result;
    result.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        Reference reference;
        reference.angle << angle(generator), angle(generator);
        if (i % 2 == 0) {  // Half of them at rest, the others on the way.
            reference.rate << 3.0 * normal(generator), 3.0 * normal(generator);
        }
        // Most errors are small, where accuracy matters most; some are as large as after a push.
        const double size = i % 3 == 0 ? 0.2 : i % 3 == 1 ? 0.05 : 0.01;
        const Vector<4> error =
            size * Vector<4>(normal(generator), normal(generator), 15.0 * normal(generator),
                             15.0 * normal(generator));
        result.push_back(expert.label(error, reference));
    }
    return result;
}

int run(const std::string& rig_file, const std::string& output) {
    const auto begin = std::chrono::steady_clock::now();
    const Rig rig = loadRig(rig_file);
    Expert expert(rig);
    std::mt19937_64 generator(1);
    const auto training = examples(expert, kTraining, generator);
    const auto checks = examples(expert, kChecks, generator);
    const std::chrono::duration<double> asking = std::chrono::steady_clock::now() - begin;
    std::cout << training.size() << " examples from the MPC in " << asking.count() << " s\n"
              << std::flush;

    // The lower link is lighter. Scaling each output to its motor's work trains both equally well.
    const Vector<2> largest(rig.torque_limits.max(0), 0.4 * rig.torque_limits.max(1));
    const NeuralPolicy policy = trainPolicy(training, largest);
    policy.save(output);
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - begin;
    std::cout << "Error on the training set " << policyError(policy, training).transpose()
              << " N m, on " << checks.size() << " new examples "
              << policyError(policy, checks).transpose() << " N m, " << elapsed.count() << " s\n"
              << "Wrote " << output << "\n";
    return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 3 || (argc > 1 && std::string(argv[1]) == "--help")) {
        std::cout << "Usage: train_policy [OUTPUT] [RIG_FILE]\n"
                     "Trains the network and writes OUTPUT (default config/policy.json).\n";
        return argc > 3 ? 2 : EXIT_SUCCESS;
    }
    try {
        return run(argc > 2 ? argv[2] : PENDULUM_RIG_FILE,
                   argc > 1 ? argv[1] : PENDULUM_POLICY_FILE);
    } catch (const std::exception& error) {
        std::cerr << "train_policy: " << error.what() << "\n";
        return EXIT_FAILURE;
    }
}
