/**
 * @file swing_up.hpp
 * @brief Planned swing-up of the double pendulum, and the controller that follows the plan.
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "pendulum/controller.hpp"
#include "pendulum/double_pendulum.hpp"

namespace pendulum {

/// Settings of the search for a swing-up.
struct SwingUpSearch {
    double period = 0.002;         ///< Control period [s].
    double duration = 2.4;         ///< Length of the motion [s].
    double torque_share = 0.75;    ///< Share of the torque limit the plan may use; the rest is
                                   ///< left for corrections.
    double shoulder_travel = 4.0;  ///< Turn from hanging that the plan may use [rad].
    double shoulder_speed = 14.0;  ///< Shoulder speed above which the search adds cost [rad/s].
    int attempts = 48;             ///< Random first guesses.
    unsigned seed = 1;             ///< Seed of the first guesses.
};

/**
 * @brief A motion from hanging at rest to upright, with feedback gains along the way.
 *
 * Only the torques are stored in a file. The states follow from the model, and the gains from a
 * Riccati recursion along the motion (time-varying LQR), so both always fit the rig in use.
 */
class SwingUpPlan {
  public:
    /**
     * @brief Computes the states and gains of a torque sequence.
     * @throws std::invalid_argument if the torques do not bring this rig upright.
     */
    SwingUpPlan(const DoublePendulum& model, double period, std::vector<double> torques);

    /**
     * @brief Searches for a swing-up by optimal control.
     *
     * Runs differential dynamic programming with limits on the torque from many random guesses, in
     * parallel, and keeps the cheapest motion that arrives. Takes seconds to a minute.
     * @throws std::runtime_error if no attempt arrives upright.
     */
    static SwingUpPlan search(const DoublePendulum& model, const TorqueLimits<1>& limits,
                              const SwingUpSearch& options = {});

    /// Reads a plan written by save(). @throws std::runtime_error if it does not fit the rig.
    static SwingUpPlan load(const std::string& path, const DoublePendulum& model);

    /// Writes the torques as JSON. @throws std::runtime_error if the file cannot be written.
    void save(const std::string& path) const;

    /// Number of control periods.
    std::size_t size() const { return torques_.size(); }
    /// Control period [s].
    double period() const { return period_; }
    /// Planned torque of a period [N m].
    double torque(std::size_t k) const { return torques_[k]; }
    /// Planned state at the start of a period; `size()` gives the last state.
    const Vector<4>& state(std::size_t k) const { return states_[k]; }
    /// Feedback gain of a period: `u = torque - gain * (x - state)`.
    const Matrix<1, 4>& gain(std::size_t k) const { return gains_[k]; }

  private:
    double period_;
    std::vector<double> torques_;
    std::vector<Vector<4>> states_;
    std::vector<Matrix<1, 4>> gains_;
};

/**
 * @brief Brings both links to rest hanging down, with the shoulder at zero turns.
 *
 * Far from hanging it acts as a spring and a damper on the shoulder, which can only take energy
 * out. Close to it a linear controller (LQR) also calms the lower link, which its own ball bearings
 * hardly do. The shoulder unwinds the way it came, so its cables stay straight.
 */
class SettleController final : public Controller<4, 1> {
  public:
    /**
     * @param model  Pendulum model.
     * @param limits Torque limits.
     * @param period Control period [s].
     */
    SettleController(const DoublePendulum& model, const TorqueLimits<1>& limits, double period);

    /// Computes the calming torque [N m].
    Vector<1> compute(const Vector<4>& state) override;
    /// Starts to wait for stillness again.
    void reset() override { still_ = 0; }

    /// True once both links have hung still for 0.3 s.
    bool settled() const;

  private:
    TorqueLimits<1> limits_;
    double period_;
    double friction_;
    Matrix<1, 4> gain_;
    int still_ = 0;
};

/// What SwingUpController is doing.
enum class SwingUpPhase : std::uint8_t {
    Settling,  ///< Turns the shoulder back to zero and calms both links until they hang still.
    Swinging,  ///< Follows the plan.
    Balancing  ///< The balancing controller holds both links upright.
};

/**
 * @brief Swings both links up and hands them to a balancing controller.
 *
 * If the links leave the plan or fall, it calms them, waits until they hang still, and tries again.
 * It balances at once if it starts with both links near upright.
 */
class SwingUpController final : public Controller<4, 1> {
  public:
    /**
     * @param model   Pendulum model, used to calm the links while they hang.
     * @param plan    Swing-up of this rig.
     * @param balance Controller that holds both links upright.
     * @param limits  Torque limits.
     * @throws std::invalid_argument if the balancing controller is missing.
     */
    SwingUpController(const DoublePendulum& model, SwingUpPlan plan,
                      std::unique_ptr<Controller<4, 1>> balance, const TorqueLimits<1>& limits);

    /// Computes the torque of the current phase [N m].
    Vector<1> compute(const Vector<4>& state) override;

    /// Starts again with settling.
    void reset() override;

    /// Current phase.
    SwingUpPhase phase() const { return phase_; }

  private:
    void settle();
    Vector<1> calm(const Vector<4>& state);

    SwingUpPlan plan_;
    std::unique_ptr<Controller<4, 1>> balance_;
    TorqueLimits<1> limits_;
    SettleController settle_;
    SwingUpPhase phase_ = SwingUpPhase::Settling;
    std::size_t step_ = 0;
};

}  // namespace pendulum
