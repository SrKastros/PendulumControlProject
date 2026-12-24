/**
 * @file neural_policy.hpp
 * @brief Small neural network that maps the pendulum state to a torque, and its training.
 */
#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief Neural network policy for balancing the double pendulum.
 *
 * Two hidden layers of tanh neurons and a tanh output, scaled to the torque limit. The output is
 * made odd in the state,
 * \f[ \tau(x) = \tfrac12\tau_{max}\left(g(x) - g(-x)\right), \f]
 * because a pendulum has no preferred side. This also makes the torque exactly zero upright.
 *
 * operator()() allocates no memory. The policy has no memory of the past, so it cannot remove the
 * steady error of a constant disturbance as PID and MPC do.
 */
class NeuralPolicy {
  public:
    static constexpr int kInputs = 4;   ///< Two angle errors and two rates.
    static constexpr int kHidden = 32;  ///< Neurons in each hidden layer.

    /// Weights of the network.
    struct Weights {
        Matrix<kHidden, kInputs> input = Matrix<kHidden, kInputs>::Zero();   ///< First layer.
        Vector<kHidden> input_bias = Vector<kHidden>::Zero();                ///< First layer bias.
        Matrix<kHidden, kHidden> hidden = Matrix<kHidden, kHidden>::Zero();  ///< Second layer.
        Vector<kHidden> hidden_bias = Vector<kHidden>::Zero();               ///< Second bias.
        Matrix<1, kHidden> output = Matrix<1, kHidden>::Zero();              ///< Output layer.
    };

    /**
     * @param weights    Network weights.
     * @param max_torque Torque at full output [N m].
     * @throws std::invalid_argument if a weight is not finite or the torque is not positive.
     */
    NeuralPolicy(const Weights& weights, double max_torque);

    /**
     * @brief Computes the torque for a state error.
     * @param error Angle errors from upright, wrapped [rad], and rates [rad/s].
     * @return Torque [N m], at most maxTorque() in size.
     */
    Vector<1> operator()(const Vector<4>& error) const;

    /// Torque at full output [N m].
    double maxTorque() const { return max_torque_; }

    /// Network weights.
    const Weights& weights() const { return weights_; }

    /**
     * @brief Reads a policy written by save().
     * @throws std::runtime_error if the file cannot be read or does not fit the network.
     */
    static NeuralPolicy load(const std::string& path);

    /// Writes the policy as JSON. @throws std::runtime_error if the file cannot be written.
    void save(const std::string& path) const;

  private:
    double evaluate(const Vector<kInputs>& scaled) const;

    Weights weights_;
    double max_torque_;
};

/// One training example: a state error and the torque an expert applies there.
struct PolicyExample {
    Vector<4> error;  ///< Angle errors [rad] and rates [rad/s].
    double torque;    ///< Expert torque [N m].
};

/// Settings of trainPolicy().
struct TrainingOptions {
    int epochs = 60;              ///< Passes over the examples.
    int batch = 256;              ///< Examples per weight update.
    double learning_rate = 3e-3;  ///< First step size of the Adam optimiser; decays to a tenth.
    std::uint64_t seed = 1;       ///< Seed of the initial weights and of the shuffling.
};

/**
 * @brief Fits the network to examples by back-propagation with the Adam optimiser.
 *
 * Minimises the mean squared torque error. The same seed and examples give the same network on the
 * same computer.
 *
 * @param examples   Training set.
 * @param max_torque Torque at full output [N m].
 * @param options    Training settings.
 * @param start      Weights to continue from, or null for random ones.
 * @return The trained policy.
 * @throws std::invalid_argument if there are no examples or a setting is out of range.
 */
NeuralPolicy trainPolicy(const std::vector<PolicyExample>& examples, double max_torque,
                         const TrainingOptions& options = {},
                         const NeuralPolicy::Weights* start = nullptr);

/// Root mean square torque error of a policy on a set of examples [N m].
double policyError(const NeuralPolicy& policy, const std::vector<PolicyExample>& examples);

}  // namespace pendulum
