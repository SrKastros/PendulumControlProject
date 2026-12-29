/**
 * @file reference_generator.hpp
 * @brief Turns a wanted pose or an endless rotation into a motion the motors can follow.
 */
#pragma once

#include <array>

#include "pendulum/double_pendulum.hpp"

namespace pendulum {

/// Limits of a planned motion, the same for both links.
struct MotionLimits {
    double speed = 6.0;          ///< [rad/s]
    double acceleration = 18.0;  ///< [rad/s^2]
};

/**
 * @brief Moves the reference of each link with limited speed and acceleration.
 *
 * A new target may arrive at any moment, also while the links move. Neither joint has a cable
 * through it, so angles count on without end and a link may turn for ever.
 */
class ReferenceGenerator {
  public:
    /**
     * @param period Time between two steps [s].
     * @param limits Limits of the motion.
     * @throws std::invalid_argument if a value is not positive.
     */
    explicit ReferenceGenerator(double period, const MotionLimits& limits = {});

    /// Starts from the angles and speeds of a state and comes to rest from there.
    void reset(const Vector<4>& state);

    /**
     * @brief Sends one link to an angle by the shorter way round and lets it rest there.
     * @param link  0 for the upper link, 1 for the lower one.
     * @param angle Absolute angle from hanging down [rad]; full turns make no difference.
     */
    void moveTo(int link, double angle);

    /**
     * @brief Turns one link without end.
     * @param link 0 for the upper link, 1 for the lower one.
     * @param rate Absolute speed, limited to MotionLimits::speed [rad/s]. Zero brings it to rest.
     */
    void spin(int link, double rate);

    /// Moves one period ahead.
    const Reference& step();

    /// Latest reference.
    const Reference& reference() const { return reference_; }

    /// True while both references rest at their targets.
    bool resting() const;

    /// Limits of the motion.
    const MotionLimits& limits() const { return limits_; }

  private:
    struct Goal {
        bool spinning = false;
        double value = 0.0;  ///< Speed [rad/s] while spinning, else the angle [rad].
    };
    double period_;
    MotionLimits limits_;
    Reference reference_;
    std::array<Goal, 2> goals_;
};

}  // namespace pendulum
