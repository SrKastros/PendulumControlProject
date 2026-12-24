/**
 * @file single_pendulum.hpp
 * @brief Rigid pendulum with a motor on its pivot.
 */
#pragma once

#include "pendulum/linear_model.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// Physical parameters of the direct-drive single pendulum, in SI units.
struct SinglePendulumParameters {
    double mass;              ///< Moving mass, without the rotor [kg].
    double com_distance;      ///< Pivot to centre of mass [m].
    double com_inertia;       ///< Inertia about the centre of mass, on the rotation axis [kg m^2].
    double rotor_inertia;     ///< Inertia of the motor rotor and shaft [kg m^2].
    double viscous_friction;  ///< Friction torque per unit speed [N m s/rad].
    double coulomb_friction;  ///< Constant-magnitude friction torque [N m].
    double coulomb_speed = 0.02;  ///< Speed over which Coulomb friction builds up [rad/s].
    double gravity = kGravity;    ///< Gravity [m/s^2].

    /// @throws std::invalid_argument if a value is not physical.
    void validate() const;
};

/**
 * @brief Direct-drive single pendulum.
 *
 * State \f$[\theta, \omega]\f$, with \f$\theta = 0\f$ hanging down, \f$\theta = \pi\f$ upright and
 * counter-clockwise positive. Input: motor torque \f$\tau\f$.
 *
 * \f[ J\dot\omega = \tau - b\,\omega - \tau_c\tanh(\omega/\omega_s) - m g l_c \sin\theta,
 * \qquad J = I_c + m l_c^2 + J_r \f]
 *
 * docs/model.md has the derivation.
 */
class SinglePendulum {
  public:
    static constexpr int kStates = 2;  ///< Number of states.
    static constexpr int kInputs = 1;  ///< Number of motors.
    using State = Vector<kStates>;     ///< Angle [rad] and rate [rad/s].
    using Input = Vector<kInputs>;     ///< Motor torque [N m].

    /// @throws std::invalid_argument if the parameters are not physical.
    explicit SinglePendulum(const SinglePendulumParameters& parameters);

    /// Time derivative of the state.
    State derivative(const State& state, const Input& torque) const;

    /// Kinetic plus potential energy [J]; zero at rest hanging down.
    double energy(const State& state) const;

    /// Rate of energy change: motor power minus friction loss [W].
    double power(const State& state, const Input& torque) const;

    /// Equilibrium at an angle, with the torque that holds it.
    Equilibrium<kStates, kInputs> equilibriumAt(double angle) const;

    /**
     * @brief Analytic linearisation about an equilibrium.
     *
     * Leaves Coulomb friction out on purpose. Its slope at zero speed is very steep, and a
     * controller designed with it would count on damping that disappears once the link moves.
     */
    LinearModel<kStates, kInputs> linearize(const Equilibrium<kStates, kInputs>& point) const;

    /// Total inertia about the pivot [kg m^2].
    double inertia() const { return inertia_; }

    /// Largest gravity torque, with the link horizontal [N m].
    double gravityTorque() const { return gravity_torque_; }

    /// Parameters the model was built from.
    const SinglePendulumParameters& parameters() const { return parameters_; }

  private:
    double frictionTorque(double rate) const;

    SinglePendulumParameters parameters_;
    double inertia_;
    double gravity_torque_;
};

}  // namespace pendulum
