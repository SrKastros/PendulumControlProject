/**
 * @file double_pendulum.hpp
 * @brief Two rigid links with a motor on each joint.
 */
#pragma once

#include "pendulum/linear_model.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// One link of the double pendulum and the joint at its upper end, in SI units.
struct LinkParameters {
    double mass;              ///< Moving mass [kg].
    double com_distance;      ///< Upper joint to centre of mass [m].
    double com_inertia;       ///< Inertia about the centre of mass, with the direct-drive
                              ///< rotor that turns with this link [kg m^2].
    double viscous_friction;  ///< Friction of the upper joint [N m s/rad].
};

/// Physical parameters of the double pendulum, in SI units.
struct DoublePendulumParameters {
    LinkParameters upper;       ///< Link on the fixed pivot; carries the second motor's stator.
    LinkParameters lower;       ///< Link on the end of the upper one.
    double upper_length;        ///< Distance between the two joints [m].
    double gravity = kGravity;  ///< Gravity [m/s^2].

    /// @throws std::invalid_argument if a value is not physical.
    void validate() const;
};

/**
 * @brief Double pendulum with a direct-drive motor on each joint.
 *
 * State \f$[\theta_1, \theta_2, \omega_1, \omega_2]\f$. Both angles are absolute, zero hanging
 * down and counter-clockwise positive. Input: the torque of each motor. The second motor pushes
 * link 2 and reacts on link 1, and its friction depends on \f$\omega_2 - \omega_1\f$. To model a
 * pendulum with a single motor, hold the other torque at zero.
 *
 * docs/model.md has the derivation.
 */
class DoublePendulum {
  public:
    static constexpr int kStates = 4;  ///< Number of states.
    static constexpr int kInputs = 2;  ///< Number of motors.
    using State = Vector<kStates>;     ///< Angles [rad], then rates [rad/s].
    using Input = Vector<kInputs>;     ///< Joint torques [N m].

    /// @throws std::invalid_argument if the parameters are not physical.
    explicit DoublePendulum(const DoublePendulumParameters& parameters);

    /// Time derivative of the state.
    State derivative(const State& state, const Input& torque) const;

    /// Kinetic plus potential energy [J]; zero at rest hanging down.
    double energy(const State& state) const;

    /// Rate of energy change: motor power minus friction loss [W].
    double power(const State& state, const Input& torque) const;

    /// Equilibrium at a pair of absolute angles, with the torques that hold it.
    Equilibrium<kStates, kInputs> equilibriumAt(double upper_angle, double lower_angle) const;

    /// Analytic linearisation about an equilibrium.
    LinearModel<kStates, kInputs> linearize(const Equilibrium<kStates, kInputs>& point) const;

  private:
    Matrix<2, 2> massMatrix(double upper_angle, double lower_angle) const;

    DoublePendulumParameters parameters_;
    double inertia_upper_;    ///< Constant term of M(0,0), about the fixed pivot.
    double inertia_lower_;    ///< Constant term of M(1,1), about the second joint.
    double coupling_;         ///< Factor of cos(theta_1 - theta_2) in the mass matrix.
    Vector<2> gravity_;       ///< Largest gravity torque of each angle.
    Matrix<2, 2> damping_;    ///< Joint friction mapped to absolute rates.
    Matrix<2, 2> input_map_;  ///< Joint torques mapped to absolute angles.
};

}  // namespace pendulum
