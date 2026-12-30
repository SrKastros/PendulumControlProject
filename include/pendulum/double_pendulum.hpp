/**
 * @file double_pendulum.hpp
 * @brief Two rigid links, each turned by its own motor in the base.
 */
#pragma once

#include "pendulum/linear_model.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/// One link and the drive that turns it, in SI units.
struct LinkParameters {
    double mass;              ///< Moving mass [kg].
    double com_distance;      ///< Upper joint to centre of mass [m].
    double com_inertia;       ///< Inertia about the centre of mass [kg m^2].
    double drive_inertia;     ///< Rotor, pulleys and shaft that turn with this link, as felt at the
                              ///< link: the rotor counts with the square of the ratio [kg m^2].
    double viscous_friction;  ///< Viscous friction of the drive, at the link [N m s/rad].
    double coulomb_friction;  ///< Dry friction of the drive, at the link [N m].
};

/// Physical parameters of the double pendulum, in SI units.
struct DoublePendulumParameters {
    LinkParameters upper;       ///< Link on the shoulder; carries the elbow.
    LinkParameters lower;       ///< Link on the elbow.
    double upper_length;        ///< Distance between the two joints [m].
    double gravity = kGravity;  ///< Gravity [m/s^2].

    /// @throws std::invalid_argument if a value is not physical.
    void validate() const;
};

/// Where both links should be at one moment, and how they should move there.
struct Reference {
    Vector<2> angle = Vector<2>::Zero();         ///< Absolute angles with full turns [rad].
    Vector<2> rate = Vector<2>::Zero();          ///< [rad/s]
    Vector<2> acceleration = Vector<2>::Zero();  ///< [rad/s^2]

    /// Angles, then rates.
    Vector<4> state() const {
        Vector<4> result;
        result << angle, rate;
        return result;
    }
};

/**
 * @brief Double pendulum with both motors in the base.
 *
 * State \f$[\theta_1, \theta_2, \omega_1, \omega_2]\f$. Both angles are absolute, zero hanging
 * down and counter-clockwise positive. Input: the torque of each drive at its link.
 *
 * The belt inside the upper link has equal pulleys, so motor 2 sets the absolute angle of the
 * lower link and its torque does not react on the upper one. That makes \f$\theta_1,\theta_2\f$
 * the natural coordinates and the input matrix the identity. Friction is counted between each
 * drive and the base; the small friction between the links is left out.
 *
 * docs/model.md has the derivation.
 */
class DoublePendulum {
  public:
    static constexpr int kStates = 4;  ///< Number of states.
    static constexpr int kInputs = 2;  ///< Number of motors.
    using State = Vector<kStates>;     ///< Angles [rad], then rates [rad/s].
    using Input = Vector<kInputs>;     ///< Torque at each link [N m].

    /// Speed over which the smoothed dry friction reverses [rad/s].
    static constexpr double kFrictionSpeed = 0.05;

    /// @throws std::invalid_argument if the parameters are not physical.
    explicit DoublePendulum(const DoublePendulumParameters& parameters);

    /**
     * @brief Time derivative of the state.
     * @param state  State.
     * @param torque Torque of each drive at its link, plus any outside torque there [N m].
     */
    State derivative(const State& state, const Input& torque) const;

    /// Torque that gives the links the wanted motion, friction included [N m].
    Input inverse(const Reference& motion) const;

    /// Kinetic plus potential energy [J]; zero at rest hanging down.
    double energy(const State& state) const;

    /// Rate of energy change: motor power minus friction loss [W].
    double power(const State& state, const Input& torque) const;

    /// Largest gravity torque of each angle [N m].
    const Vector<2>& gravityTorque() const { return gravity_; }

    /// Symmetric mass matrix for an angle \f$\theta_1-\theta_2\f$ between the links [kg m^2].
    Matrix<2, 2> massMatrix(double difference) const;

    /**
     * @brief Analytic linearisation about any state, at rest or moving.
     *
     * Dry friction is left out: its slope at rest would look like a very strong damper.
     */
    LinearModel<kStates, kInputs> linearize(const State& state, const Input& torque) const;

    /// Physical parameters.
    const DoublePendulumParameters& parameters() const { return parameters_; }

  private:
    Vector<2> friction(const Vector<2>& rates) const;
    /// Centrifugal and gravity torques.
    Vector<2> bias(const State& state) const;

    DoublePendulumParameters parameters_;
    double inertia_upper_;  ///< Constant term of M(0,0), about the shoulder.
    double inertia_lower_;  ///< Constant term of M(1,1), about the elbow.
    double coupling_;       ///< Factor of cos(theta_1 - theta_2) in the mass matrix.
    Vector<2> gravity_;     ///< Largest gravity torque of each angle.
};

}  // namespace pendulum
