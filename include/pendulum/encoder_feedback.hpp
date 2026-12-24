/**
 * @file encoder_feedback.hpp
 * @brief Simulated encoders and observer between a simulation and a controller.
 */
#pragma once

#include <cmath>
#include <numbers>
#include <random>

#include "pendulum/controller.hpp"
#include "pendulum/state_observer.hpp"

namespace pendulum {

/// Errors of the simulated encoders.
struct EncoderModel {
    double resolution = 2.0 * std::numbers::pi / 16384.0;  ///< One count of an AS5048A [rad].
    double noise = 0.001;        ///< Random error of each reading, RMS [rad].
    double shoulder_zero = 0.0;  ///< Error of the shoulder's zero position [rad].
    double elbow_zero = 0.0;     ///< Error of the elbow's zero position [rad].
    unsigned seed = 1;           ///< Seed of the random errors.
};

/**
 * @brief Gives a controller only what the real rig could measure.
 *
 * A simulation passes the exact state. This class turns it into two encoder readings, the elbow's
 * relative to the upper link, and passes the observer's estimate to the controller.
 */
class EncoderFeedback final : public Controller<4, 1> {
  public:
    /**
     * @param inner    Controller to run; must outlive this object.
     * @param model    Model for the observer, which may differ from the simulated pendulum.
     * @param period   Control period [s].
     * @param encoders Errors of the encoders.
     */
    EncoderFeedback(Controller<4, 1>& inner, const DoublePendulum& model, double period,
                    const EncoderModel& encoders = {})
        : inner_(inner),
          observer_(model, period),
          encoders_(encoders),
          generator_(encoders.seed),
          noise_(0.0, encoders.noise > 0.0 ? encoders.noise : 1.0) {}

    /// Measures the true state, updates the observer and runs the inner controller.
    Vector<1> compute(const Vector<4>& state) override {
        const double shoulder = read(state(0) + encoders_.shoulder_zero);
        const double elbow = read(state(1) - state(0) + encoders_.elbow_zero);
        const Vector<2> angles(shoulder, shoulder + elbow);
        if (first_) {
            observer_.reset(angles);
            first_ = false;
        } else {
            observer_.update(angles, torque_(0));
        }
        torque_ = inner_.compute(observer_.state());
        return torque_;
    }

    void reset() override {
        inner_.reset();
        torque_.setZero();
        first_ = true;
    }

  private:
    double read(double angle) {
        const double noisy = angle + (encoders_.noise > 0.0 ? noise_(generator_) : 0.0);
        return encoders_.resolution > 0.0
                   ? encoders_.resolution * std::round(noisy / encoders_.resolution)
                   : noisy;
    }

    Controller<4, 1>& inner_;
    StateObserver observer_;
    EncoderModel encoders_;
    std::mt19937 generator_;
    std::normal_distribution<double> noise_;
    Vector<1> torque_ = Vector<1>::Zero();
    bool first_ = true;
};

}  // namespace pendulum
