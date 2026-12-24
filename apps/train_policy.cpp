/**
 * @file train_policy.cpp
 * @brief Trains the neural network to imitate the MPC.
 *
 * Imitating only states the expert visits fails, because small errors lead the network to states it
 * has never seen. So after a first fit the network drives the simulated pendulum itself, the MPC
 * says what it would have done in every state reached, and the network is fitted again to all
 * examples so far (dataset aggregation, "DAgger", Ross et al. 2011).
 */
#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/integrator.hpp"
#include "pendulum/neural_policy.hpp"

namespace {

using namespace pendulum;

constexpr double kPeriod = 0.002;
constexpr int kFirstExamples = 40000;
constexpr int kRounds = 5;
constexpr int kRunsPerRound = 200;
constexpr int kPeriodsPerRun = 1000;
constexpr int kKeepEvery = 10;  // Neighbouring samples are nearly equal, so most are skipped.

/// The expert without memory, so that one state always gives one torque.
class Expert {
  public:
    explicit Expert(const Rig& rig) : mpc_(makeMpc(rig, kPeriod, 0.0)) {}

    PolicyExample label(const Vector<2>& error) {
        mpc_->reset();
        return {error, mpc_->compute(Vector<2>(kPi + error(0), error(1)))(0)};
    }

  private:
    std::unique_ptr<Controller<2, 1>> mpc_;
};

/// A rig with up to 20% more or less mass and friction, so the network does not rely on exact ones.
SinglePendulum randomPlant(const Rig& rig, std::mt19937_64& generator) {
    std::uniform_real_distribution<double> factor(0.8, 1.2);
    SinglePendulumParameters p = rig.pendulum;
    const double mass = factor(generator);
    p.mass *= mass;
    p.com_inertia *= mass;
    p.viscous_friction *= factor(generator);
    p.coulomb_friction *= factor(generator);
    return SinglePendulum(p);
}

int run(const std::string& rig_file, const std::string& output) {
    const auto begin = std::chrono::steady_clock::now();
    const Rig rig = loadRig(rig_file);
    const double limit = rig.torque_limits.max(0);
    Expert expert(rig);
    std::mt19937_64 generator(1);
    std::uniform_real_distribution<double> any_angle(-kPi, kPi);
    std::normal_distribution<double> rate(0.0, 5.0);
    std::normal_distribution<double> near(0.0, 0.15);

    std::vector<PolicyExample> examples;
    for (int i = 0; i < kFirstExamples; ++i) {
        // Half of the examples are close to upright, where accuracy matters most.
        const Vector<2> error = i % 2 == 0 ? Vector<2>(any_angle(generator), rate(generator))
                                           : Vector<2>(near(generator), 5.0 * near(generator));
        examples.push_back(expert.label(error));
    }

    TrainingOptions options;
    NeuralPolicy policy = trainPolicy(examples, limit, options);
    for (int round = 1; round <= kRounds; ++round) {
        std::cout << "Round " << round << ": " << examples.size() << " examples, torque error "
                  << policyError(policy, examples) << " N m\n";
        for (int i = 0; i < kRunsPerRound; ++i) {
            const SinglePendulum plant = randomPlant(rig, generator);
            Vector<2> state(kPi + any_angle(generator), 0.4 * rate(generator));
            for (int k = 0; k < kPeriodsPerRun; ++k) {
                const Vector<2> error(wrapAngle(state(0) - kPi), state(1));
                if (k % kKeepEvery == 0) {
                    examples.push_back(expert.label(error));
                }
                state = rk4Step(plant, state, policy(error), kPeriod);
            }
        }
        options.seed = static_cast<std::uint64_t>(round) + 1;
        options.epochs = round == kRounds ? 60 : 20;
        const NeuralPolicy::Weights start = policy.weights();
        policy = trainPolicy(examples, limit, options, &start);
    }
    policy.save(output);
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - begin;
    std::cout << "Final torque error " << policyError(policy, examples) << " N m on "
              << examples.size() << " examples, " << elapsed.count() << " s\n"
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
