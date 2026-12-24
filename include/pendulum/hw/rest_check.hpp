/// @file rest_check.hpp
/// @brief Before each run, checks that the encoder reads about zero with the arm hanging still.
///
/// On the ReadyToSky 5010 the magnet is only glued to the shaft, and the arm is held by a nut
/// that reversing torque can loosen. Either slip shows up as a wrong angle at rest.
/// Friction can hold the arm several degrees off the bottom, so small slips stay hidden.
#pragma once

#include <cmath>

#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// Watches the hanging arm and passes once it has been still near zero for long enough.
class RestCheck {
  public:
    /// @param tolerance [rad] accepted reading at rest. Friction alone explains about 6 degrees.
    /// @param hold_time How long the arm must stay still.
    RestCheck(double tolerance, Micros hold_time) : tolerance_(tolerance), hold_time_(hold_time) {}

    /// @brief Adds one reading.
    /// @param angle [rad] wrapped to one turn, zero hanging down.
    /// @param now   Time of the reading.
    void add(double angle, Micros now) {
        const bool near_zero = std::abs(angle) <= tolerance_;
        if (!near_zero || since_ < 0 || std::abs(angle - reference_) > kStill) {
            since_ = near_zero ? now : -1;
            reference_ = angle;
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
    double tolerance_;
    Micros hold_time_;
    double reference_ = 0.0;
    Micros since_ = -1;
    bool passed_ = false;
};

}  // namespace pendulum::hw
