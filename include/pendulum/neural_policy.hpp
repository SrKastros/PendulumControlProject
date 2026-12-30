/**
 * @file neural_policy.hpp
 * @brief Small neural network that maps a tracking error and a pose to torques, and its training.
 */
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

#include "pendulum/tracking_controller.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief Neural network that corrects tracking errors at any pose of the double pendulum.
 *
 * Two hidden layers of tanh neurons and a tanh output for each motor. The output is made odd in
 * the error e, for a pose p,
 * \f[ v(e,p) = \tfrac12 S\left(g(e,p) - g(-e,p)\right), \f]
 * with S the largest correction of each motor. So the correction is exactly zero without an error.
 *
 * operator()() allocates no memory. The policy has no memory of the past; the estimate of
 * TrackingController removes steady errors for it.
 */
class NeuralPolicy {
  public:
    static constexpr int kFeatures = 8;  ///< Four errors, then sine and cosine of both angles.
    static constexpr int kHidden = 32;   ///< Neurons in each hidden layer.
    static constexpr int kOutputs = 2;   ///< Motors.

    /// Weights of the network.
    struct Weights {
        /// First layer.
        Matrix<kHidden, kFeatures> input = Matrix<kHidden, kFeatures>::Zero();
        Vector<kHidden> input_bias = Vector<kHidden>::Zero();                ///< First layer bias.
        Matrix<kHidden, kHidden> hidden = Matrix<kHidden, kHidden>::Zero();  ///< Second layer.
        Vector<kHidden> hidden_bias = Vector<kHidden>::Zero();               ///< Second bias.
        Matrix<kOutputs, kHidden> output = Matrix<kOutputs, kHidden>::Zero();  ///< Output layer.
    };

    /**
     * @param weights        Network weights.
     * @param max_correction Correction of each motor at full output [N m].
     * @throws std::invalid_argument if a weight is not finite or a correction is not positive.
     */
    NeuralPolicy(const Weights& weights, const Vector<2>& max_correction);

    /**
     * @brief Computes the correction for an error at a pose.
     * @param error Angle errors [rad] and rate errors [rad/s].
     * @param pose  Reference angles of both links [rad].
     * @return Correction [N m], at most maxCorrection() in size.
     */
    Vector<2> operator()(const Vector<4>& error, const Vector<2>& pose) const;

    /// Correction at full output [N m].
    const Vector<2>& maxCorrection() const { return max_correction_; }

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
    Vector<kOutputs> evaluate(const Vector<kFeatures>& features) const;

    Weights weights_;
    Vector<2> max_correction_;
};

/// Lets a trained policy act as a feedback law.
class NeuralLaw final : public FeedbackLaw {
  public:
    /// @param policy Trained policy.
    explicit NeuralLaw(const NeuralPolicy& policy) : policy_(policy) {}
    Vector<2> correction(const TrackingProblem& problem) override {
        return policy_(problem.error, problem.reference.angle);
    }

  private:
    NeuralPolicy policy_;
};

/// One training example: an error at a pose and the correction an expert applies there.
struct PolicyExample {
    Vector<4> error;       ///< Angle errors [rad] and rate errors [rad/s].
    Vector<2> pose;        ///< Reference angles [rad].
    Vector<2> correction;  ///< Expert correction [N m].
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
 * Minimises the mean squared error of the corrections, each relative to its largest value. The
 * same seed and examples give the same network on the same computer.
 *
 * @param examples       Training set.
 * @param max_correction Correction of each motor at full output [N m].
 * @param options        Training settings.
 * @param start          Weights to continue from, or null for random ones.
 * @return The trained policy.
 * @throws std::invalid_argument if there are no examples or a setting is out of range.
 */
NeuralPolicy trainPolicy(const std::vector<PolicyExample>& examples,
                         const Vector<2>& max_correction, const TrainingOptions& options = {},
                         const NeuralPolicy::Weights* start = nullptr);

/// Root mean square error of a policy on a set of examples, for each motor [N m].
Vector<2> policyError(const NeuralPolicy& policy, const std::vector<PolicyExample>& examples);

}  // namespace pendulum
