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
constexpr int kKeepEvery = 10;   // Neighbouring samples are nearly equal, so most are skipped.
constexpr double kFallen = 0.8;  // A link this far from upright cannot be caught [rad].

/// The expert without memory, so that one state always gives one torque.
class Expert {
  public:
    explicit Expert(const Rig& rig) : mpc_(makeMpc(rig, kPeriod, 0.0)) {}

    PolicyExample label(const Vector<4>& error) {
        mpc_->reset();
        return {error, mpc_->compute(DoublePendulum::upright().state + error)(0)};
    }

  private:
    std::unique_ptr<Controller<4, 1>> mpc_;
};

/// Errors from upright, in the proportions that occur while balancing.
Vector<4> randomError(std::mt19937_64& generator, double size) {
    std::normal_distribution<double> normal(0.0, size);
    return {normal(generator), 0.5 * normal(generator), 5.0 * normal(generator),
            4.0 * normal(generator)};
}

/// A rig with up to 20% more or less mass and friction, so the network does not rely on exact ones.
DoublePendulum randomPlant(const Rig& rig, std::mt19937_64& generator) {
    std::uniform_real_distribution<double> factor(0.8, 1.2);
    DoublePendulumParameters p = rig.pendulum;
    for (LinkParameters* link : {&p.upper, &p.lower}) {
        const double mass = factor(generator);
        link->mass *= mass;
        link->com_inertia *= mass;
        link->viscous_friction *= factor(generator);
        link->coulomb_friction *= factor(generator);
    }
    return DoublePendulum(p);
}

int run(const std::string& rig_file, const std::string& output) {
    const auto begin = std::chrono::steady_clock::now();
    const Rig rig = loadRig(rig_file);
    const double limit = rig.torque_limits.max(0);
    Expert expert(rig);
    std::mt19937_64 generator(1);

    std::vector<PolicyExample> examples;
    examples.reserve(kFirstExamples);
    for (int i = 0; i < kFirstExamples; ++i) {
        // Half of the examples are close to upright, where accuracy matters most.
        examples.push_back(expert.label(randomError(generator, i % 2 == 0 ? 0.25 : 0.04)));
    }

    TrainingOptions options;
    NeuralPolicy policy = trainPolicy(examples, limit, options);
    for (int round = 1; round <= kRounds; ++round) {
        std::cout << "Round " << round << ": " << examples.size() << " examples, torque error "
                  << policyError(policy, examples) << " N m\n"
                  << std::flush;
        for (int i = 0; i < kRunsPerRound; ++i) {
            const DoublePendulum plant = randomPlant(rig, generator);
            Vector<4> state = DoublePendulum::upright().state + randomError(generator, 0.12);
            for (int k = 0; k < kPeriodsPerRun; ++k) {
                const Vector<4> error = stateError<4>(state, DoublePendulum::upright().state);
                if (error.head<2>().cwiseAbs().maxCoeff() > kFallen) {
                    break;
                }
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
