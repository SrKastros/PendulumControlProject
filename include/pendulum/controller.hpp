/**
 * @file controller.hpp
 * @brief Interface that every controller implements, and the adapter for learned policies.
 */
#pragma once

#include <functional>
#include <stdexcept>
#include <utility>

#include "pendulum/linear_model.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief A feedback controller that runs once per fixed control period.
 *
 * The simulator, and later the hardware loop, only know this interface, so PID, MPC and a learned
 * policy can be swapped without changing either.
 */
template <int NX, int NU>
class Controller {
  public:
    virtual ~Controller() = default;

    /**
     * @brief Computes the torque to hold until the next call.
     * @param state Measured or estimated state.
     * @return Torque command within the torque limits [N m].
     */
    virtual Vector<NU> compute(const Vector<NX>& state) = 0;

    /// Clears all memory of past calls. Call it before each run.
    virtual void reset() = 0;
};

/**
 * @brief Runs a learned policy, or any other function, as a controller.
 *
 * The policy receives the state error, with wrapped angles, and returns the torque to add to the
 * equilibrium torque. Its output is not trusted: it is clamped to the limits, and a NaN or
 * infinity switches the torque to zero until reset().
 */
template <int NX, int NU>
class PolicyController final : public Controller<NX, NU> {
  public:
    /// Maps a state error to a torque deviation, for example by neural network inference.
    using Policy = std::function<Vector<NU>(const Vector<NX>&)>;

    /**
     * @param policy Function to run each period.
     * @param target Equilibrium to hold.
     * @param limits Torque limits.
     * @throws std::invalid_argument if the policy is empty or the limits are invalid.
     */
    PolicyController(Policy policy, const Equilibrium<NX, NU>& target,
                     const TorqueLimits<NU>& limits)
        : policy_(std::move(policy)), target_(target), limits_(limits) {
        limits_.validate();
        if (!policy_) {
            throw std::invalid_argument("policy must not be empty");
        }
    }

    Vector<NU> compute(const Vector<NX>& state) override {
        if (faulted_) {
            return Vector<NU>::Zero();
        }
        const Vector<NU> torque = target_.input + policy_(stateError<NX>(state, target_.state));
        if (!torque.allFinite()) {
            faulted_ = true;
            return Vector<NU>::Zero();
        }
        return limits_.clamp(torque);
    }

    void reset() override { faulted_ = false; }

    /// True once the policy has returned a NaN or infinity.
    bool faulted() const { return faulted_; }

  private:
    Policy policy_;
    Equilibrium<NX, NU> target_;
    TorqueLimits<NU> limits_;
    bool faulted_ = false;
};

}  // namespace pendulum
