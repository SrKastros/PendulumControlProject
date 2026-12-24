/**
 * @file double_pendulum.hpp
 * @brief Two rigid links: a motor turns the shoulder and the elbow swings freely.
 */
#pragma once

#include "pendulum/linear_model.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// One link and the joint at its upper end, in SI units.
struct LinkParameters {
    double mass;              ///< Moving mass [kg].
    double com_distance;      ///< Upper joint to centre of mass [m].
    double com_inertia;       ///< Inertia about the centre of mass, with the direct-drive
                              ///< rotor that turns with this link [kg m^2].
    double viscous_friction;  ///< Viscous friction of the upper joint [N m s/rad].
    double coulomb_friction;  ///< Dry friction of the upper joint [N m].
};

/// Physical parameters of the double pendulum, in SI units.
struct DoublePendulumParameters {
    LinkParameters upper;       ///< Link on the motor shaft; carries the elbow.
    LinkParameters lower;       ///< Link on the elbow.
    double upper_length;        ///< Distance between the two joints [m].
    double gravity = kGravity;  ///< Gravity [m/s^2].

    /// @throws std::invalid_argument if a value is not physical.
    void validate() const;
};

/**
 * @brief Double pendulum with a direct-drive motor on the shoulder only, also called a Pendubot.
 *
 * State \f$[\theta_1, \theta_2, \omega_1, \omega_2]\f$. Both angles are absolute, zero hanging
 * down and counter-clockwise positive. Input: the motor torque. Friction of the elbow depends on
 * \f$\omega_2 - \omega_1\f$ and acts on both links.
 *
 * docs/model.md has the derivation.
 */
class DoublePendulum {
  public:
    static constexpr int kStates = 4;  ///< Number of states.
    static constexpr int kInputs = 1;  ///< Number of motors.
    using State = Vector<kStates>;     ///< Angles [rad], then rates [rad/s].
    using Input = Vector<kInputs>;     ///< Motor torque [N m].

    /// Speed over which the smoothed dry friction reverses [rad/s].
    static constexpr double kFrictionSpeed = 0.05;

    /// @throws std::invalid_argument if the parameters are not physical.
    explicit DoublePendulum(const DoublePendulumParameters& parameters);

    /**
     * @brief Time derivative of the state.
     * @param state  State.
     * @param torque Motor torque [N m].
     * @param push   Torque of an outside force on each link, about its upper joint [N m].
     */
    State derivative(const State& state, const Input& torque,
                     const Vector<2>& push = Vector<2>::Zero()) const;

    /// Kinetic plus potential energy [J]; zero at rest hanging down.
    double energy(const State& state) const;

    /// Rate of energy change: motor power minus friction loss [W].
    double power(const State& state, const Input& torque) const;

    /// Largest gravity torque of each angle [N m]. Their sum loads the motor when both are level.
    const Vector<2>& gravityTorque() const { return gravity_; }

    /// Both links upright and at rest. It needs no torque.
    static Equilibrium<kStates, kInputs> upright() {
        return {State(kPi, kPi, 0.0, 0.0), Input::Zero()};
    }

    /**
     * @brief Analytic linearisation about any state, at rest or moving.
     *
     * Dry friction is left out: its slope at rest would look like a very strong damper.
     */
    LinearModel<kStates, kInputs> linearize(const State& state, const Input& torque) const;

    /// Physical parameters.
    const DoublePendulumParameters& parameters() const { return parameters_; }

  private:
    Matrix<2, 2> massMatrix(double difference) const;
    Vector<2> friction(const Vector<2>& rates) const;

    DoublePendulumParameters parameters_;
    double inertia_upper_;  ///< Constant term of M(0,0), about the shoulder.
    double inertia_lower_;  ///< Constant term of M(1,1), about the elbow.
    double coupling_;       ///< Factor of cos(theta_1 - theta_2) in the mass matrix.
    Vector<2> gravity_;     ///< Largest gravity torque of each angle.
};

}  // namespace pendulum
