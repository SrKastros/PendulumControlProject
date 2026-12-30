/**
 * @file plant.hpp
 * @brief The moving links, computed by any physics engine.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum::sim {

/**
 * @brief The links and everything that turns with them, without the drive.
 *
 * State and torque follow the conventions of DoublePendulum: absolute angles, and the torque of
 * each drive at its link, with motor 2 reacting on the tower and not on link 1.
 */
class Plant {
  public:
    virtual ~Plant() = default;

    /// Angles [rad], then speeds [rad/s] of both links.
    virtual Vector<4> state() const = 0;

    /// Places the links.
    virtual void setState(const Vector<4>& state) = 0;

    /**
     * @brief Moves ahead with constant torques.
     * @param torque Torque on each link [N m].
     * @param step   Time to simulate [s].
     */
    virtual void step(const Vector<2>& torque, double step) = 0;
};

/// The equations of docs/model.md, integrated by Runge-Kutta.
class EquationPlant final : public Plant {
  public:
    /**
     * @param model Both links.
     * @param start State at the start.
     */
    explicit EquationPlant(const DoublePendulum& model, const Vector<4>& start = Vector<4>::Zero())
        : model_(model), state_(start) {}

    Vector<4> state() const override { return state_; }
    void setState(const Vector<4>& state) override { state_ = state; }
    void step(const Vector<2>& torque, double step) override;

  private:
    DoublePendulum model_;
    Vector<4> state_;
};

}  // namespace pendulum::sim
