/**
 * @file swing_up.hpp
 * @brief Energy swing-up that hands over to a balancing controller near the top.
 */
#pragma once

#include <memory>

#include "pendulum/controller.hpp"
#include "pendulum/single_pendulum.hpp"

namespace pendulum {

/**
 * @brief Pumps the link up with little torque, then lets another controller catch it.
 *
 * While swinging, the torque follows the speed, so every moment adds energy until the link has
 * exactly the energy it needs to rest upright:
 * \f[ \tau = \mathrm{sat}\left(k\,(E_{up} - E)\right)\,\mathrm{sign}(\omega) \f]
 *
 * It hands over when the balancing torque can win against gravity. Upright, the falling motion is
 * \f$z = e + \omega/\lambda\f$ with \f$\lambda = \sqrt{m g l_c/J}\f$, and a motor can stop it only
 * while \f$|z| < \tau_{max}/(m g l_c)\f$. The controller uses 70% of that range to catch the link,
 * and goes back to swinging when the whole range is left.
 */
class SwingUpController final : public Controller<2, 1> {
  public:
    /**
     * @param model        Pendulum model.
     * @param balance      Controller that holds the link upright.
     * @param swing_torque Largest torque while swinging [N m]; must exceed the Coulomb friction.
     * @param limits       Torque limits while balancing.
     * @throws std::invalid_argument if a value is invalid or the balancing controller is missing.
     */
    SwingUpController(const SinglePendulum& model, std::unique_ptr<Controller<2, 1>> balance,
                      double swing_torque, const TorqueLimits<1>& limits);

    /// Computes the swinging or the balancing torque [N m].
    Vector<1> compute(const Vector<2>& state) override;

    /// Starts again with the swinging phase.
    void reset() override;

    /// True once the balancing controller has taken over.
    bool balancing() const { return balancing_; }

  private:
    SinglePendulum model_;
    std::unique_ptr<Controller<2, 1>> balance_;
    double swing_torque_;
    TorqueLimits<1> limits_;
    double top_energy_;
    double fall_rate_;
    double reach_;
    bool balancing_ = false;
};

}  // namespace pendulum
