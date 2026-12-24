/// @file rest_check.hpp
/// @brief Before each run, checks that both encoders read right while the links hang still.
///
/// The magnets are glued and the upper link is held by a nut that reversing torque can loosen.
/// Any slip shows up as a wrong angle at rest. The motor's friction can hold the upper link several
/// degrees off, but the lower link hangs from ball bearings and points straight down. It works as a
/// plumb line: the sum of both readings must be close to zero.
#pragma once

#include <cmath>

#include "pendulum/hw/types.hpp"
#include "pendulum/types.hpp"

namespace pendulum::hw {

/// Watches the hanging links and passes once they have been still for long enough.
class RestCheck {
  public:
    /**
     * @param shoulder_tolerance Accepted reading of the shoulder [rad]. Friction explains about 5
     *                           degrees.
     * @param lower_tolerance    Accepted angle of the lower link from vertical [rad].
     * @param hold_time          How long both must stay still.
     */
    RestCheck(double shoulder_tolerance, double lower_tolerance, Micros hold_time)
        : shoulder_tolerance_(shoulder_tolerance),
          lower_tolerance_(lower_tolerance),
          hold_time_(hold_time) {}

    /**
     * @brief Adds one reading.
     * @param shoulder Shoulder angle [rad] with its full turns, because the cables wind up.
     * @param elbow    Angle between the links [rad].
     * @param now      Time of the reading.
     */
    void add(double shoulder, double elbow, Micros now) {
        const double lower = wrapAngle(shoulder + elbow);
        const bool hanging =
            std::abs(shoulder) <= shoulder_tolerance_ && std::abs(lower) <= lower_tolerance_;
        const bool still =
            std::abs(shoulder - shoulder_) <= kStill && std::abs(lower - lower_) <= kStill;
        if (!hanging || since_ < 0 || !still) {
            since_ = hanging ? now : -1;
            shoulder_ = shoulder;
            lower_ = lower;
        } else if (now - since_ >= hold_time_) {
            passed_ = true;
        }
    }

    /// Call when a run starts, so the next run needs a new check.
    void requireAgain() {
        passed_ = false;
        since_ = -1;
    }

    /// True from a passed check until the next run starts.
    bool passed() const { return passed_; }

  private:
    static constexpr double kStill = 0.0175;  ///< [rad] 1 degree, well above encoder noise.
    double shoulder_tolerance_;
    double lower_tolerance_;
    Micros hold_time_;
    double shoulder_ = 0.0;
    double lower_ = 0.0;
    Micros since_ = -1;
    bool passed_ = false;
};

}  // namespace pendulum::hw
