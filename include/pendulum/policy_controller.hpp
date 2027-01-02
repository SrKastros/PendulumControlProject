/**
 * @file policy_controller.hpp
 * @brief Runs a policy that was trained by reinforcement learning in MuJoCo or Isaac Lab.
 */
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// Shape of one hidden neuron.
enum class Activation : std::uint8_t { Elu, Tanh, Relu };

/// A trained network and what its numbers mean. Written by `pendulum_lab.export`.
struct PolicyNetwork {
    /// One fully connected layer.
    struct Layer {
        Eigen::MatrixXd weight;  ///< Outputs by inputs.
        Eigen::VectorXd bias;    ///< One per output.
    };
    ControlMode mode = ControlMode::Torque;   ///< Meaning of the action.
    Activation activation = Activation::Elu;  ///< Of every layer but the last, which has none.
    Eigen::VectorXd mean;                     ///< Subtracted from the observation.
    Eigen::VectorXd deviation;                ///< Divides the observation; positive.
    std::vector<Layer> layers;                ///< From the observation to the action.
    double period = kControlPeriodSeconds;    ///< Control period of the training [s].

    /**
     * @brief Reads a policy file.
     * @throws std::runtime_error if it cannot be read or its sizes do not fit.
     */
    static PolicyNetwork load(const std::string& path);
};

/**
 * @brief Turns the state and the reference into the observation of the network, and its action
 *        into a command.
 *
 * `python/pendulum_lab/task.py` does the same for thousands of simulated robots, and a test
 * compares both. The observation has kObservations numbers of about unit size:
 *
 * | Numbers | Content | Divided by |
 * | --- | --- | --- |
 * | 0, 1 | Angle minus reference, both links | 0.25 rad |
 * | 2, 3 | Speed minus reference | 4 rad/s |
 * | 4 to 7 | Sine and cosine of link 1, then of link 2 | 1 |
 * | 8, 9 | Speed of the reference | 6 rad/s |
 * | 10, 11 | Acceleration of the reference | 18 rad/s² |
 * | 12, 13 | Integral of the angle error, limited to kIntegralLimit | 0.05 rad s |
 * | 14, 15 | Last action | 1 |
 *
 * | Mode | Command for an action a in [-1, 1] |
 * | --- | --- |
 * | Torque | a times the torque limit |
 * | Velocity | speed of the reference plus a times kVelocityScale |
 * | Position | reference plus a times kPositionScale, with its speed |
 *
 * compute() allocates no memory.
 */
class PolicyController final : public Controller {
  public:
    static constexpr int kObservations = 16;        ///< Inputs of the network.
    static constexpr double kIntegralLimit = 0.05;  ///< [rad s]
    static constexpr double kVelocityScale = 3.0;   ///< [rad/s]
    static constexpr double kPositionScale = 0.25;  ///< [rad]
    using Observation = Vector<kObservations>;      ///< See the table above.

    /**
     * @param network Trained policy.
     * @param limits  Torque limits, which scale the action in torque mode.
     * @param period  Control period; must be that of the training [s].
     * @throws std::invalid_argument if the network does not fit this controller.
     */
    PolicyController(PolicyNetwork network, const TorqueLimits<2>& limits, double period);

    JointCommand compute(const Vector<4>& state, const Reference& reference) override;
    ControlMode mode() const override { return network_.mode; }
    void reset() override;

    /// Observation of the latest compute().
    const Observation& observation() const { return observation_; }
    /// Action of the latest compute(), within [-1, 1].
    const Vector<2>& action() const { return action_; }

  private:
    void evaluate();

    PolicyNetwork network_;
    TorqueLimits<2> limits_;
    double period_;
    Observation observation_ = Observation::Zero();
    Vector<2> integral_ = Vector<2>::Zero();
    Vector<2> action_ = Vector<2>::Zero();
    std::vector<Eigen::VectorXd> outputs_;  ///< Working memory, one vector per layer.
    Eigen::VectorXd input_;                 ///< Normalised observation.
};

}  // namespace pendulum
