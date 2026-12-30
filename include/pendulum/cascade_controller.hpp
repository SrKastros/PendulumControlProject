/**
 * @file cascade_controller.hpp
 * @brief Lets the drive itself follow the reference.
 */
#pragma once

#include "pendulum/controller.hpp"
#include "pendulum/double_pendulum.hpp"

namespace pendulum {

/**
 * @brief Sends the reference as a position command, with its speed and the torque of the model.
 *
 * The loops that correct errors run at 8 kHz inside the ODrive, see AxisLaw. This controller has no
 * feedback of its own, so it is the simplest user of ControlMode::Position.
 */
class CascadeController final : public Controller {
  public:
    /**
     * @param model  Pendulum model for the added torque.
     * @param limits Limits of that torque.
     * @param period Control period [s].
     */
    CascadeController(const DoublePendulum& model, const TorqueLimits<2>& limits, double period)
        : model_(model), limits_(limits), period_(period) {}

    JointCommand compute(const Vector<4>& /*state*/, const Reference& reference) override {
        // The drive holds this angle for a whole period, so send the one of its middle.
        const Vector<2> middle = reference.angle + 0.5 * period_ * reference.rate;
        return JointCommand::ofPosition(middle, reference.rate,
                                        limits_.clamp(model_.inverse(reference)));
    }
    ControlMode mode() const override { return ControlMode::Position; }
    void reset() override {}

  private:
    DoublePendulum model_;
    TorqueLimits<2> limits_;
    double period_;
};

}  // namespace pendulum
