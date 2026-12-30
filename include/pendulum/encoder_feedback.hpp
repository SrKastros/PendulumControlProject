/**
 * @file encoder_feedback.hpp
 * @brief Simulated motor encoders and observer between a simulation and a controller.
 */
#pragma once

#include <cmath>
#include <random>

#include "pendulum/controller.hpp"
#include "pendulum/drive_law.hpp"
#include "pendulum/state_observer.hpp"

namespace pendulum {

/// Errors of the simulated encoders, which sit on the motors.
struct EncoderModel {
    double resolution = 2.0 * kPi / 16384.0;   ///< One count of an AS5048A [rad of the motor].
    double noise = 0.001;                      ///< Random error, RMS [rad of the motor].
    double ratio = 3.75;                       ///< Motor turns per turn of the link.
    Vector<2> zero_error = Vector<2>::Zero();  ///< Error of each zero, at the link [rad].
    unsigned seed = 1;                         ///< Seed of the random errors.
};

/**
 * @brief Gives a controller only what the real rig could measure.
 *
 * A simulation passes the exact state. This class turns it into two encoder readings and passes the
 * observer's estimate to the controller.
 */
class EncoderFeedback final : public Controller {
  public:
    /**
     * @param inner    Controller to run; must outlive this object.
     * @param model    Model for the observer, which may differ from the simulated pendulum.
     * @param period   Control period [s].
     * @param encoders Errors of the encoders.
     * @param tuning   Control law inside the drive.
     */
    EncoderFeedback(Controller& inner, const DoublePendulum& model, double period,
                    const EncoderModel& encoders = {}, const DriveTuning& tuning = {})
        : inner_(inner),
          observer_(model, period),
          stage_(tuning),
          period_(period),
          encoders_(encoders),
          generator_(encoders.seed),
          noise_(0.0, encoders.noise > 0.0 ? encoders.noise : 1.0) {}

    /// Measures the true state, updates the observer and runs the inner controller.
    JointCommand compute(const Vector<4>& state, const Reference& reference) override {
        const Vector<2> angles(read(state(0) + encoders_.zero_error(0)),
                               read(state(1) + encoders_.zero_error(1)));
        if (first_) {
            observer_.reset(angles);
            first_ = false;
        } else {
            observer_.update(angles, torque_);
        }
        const JointCommand command = inner_.compute(observer_.state(), reference);
        torque_ = command.mode == ControlMode::Torque
                      ? command.torque
                      : stage_.torque(command, observer_.state(), period_);
        return command;
    }

    ControlMode mode() const override { return inner_.mode(); }

    void reset() override {
        inner_.reset();
        stage_.reset();
        torque_.setZero();
        first_ = true;
    }

  private:
    double read(double angle) {
        double motor = encoders_.ratio * angle;
        if (encoders_.noise > 0.0) {
            motor += noise_(generator_);
        }
        if (encoders_.resolution > 0.0) {
            motor = encoders_.resolution * std::round(motor / encoders_.resolution);
        }
        return motor / encoders_.ratio;
    }

    Controller& inner_;
    StateObserver observer_;
    DriveStage stage_;
    double period_;
    EncoderModel encoders_;
    std::mt19937 generator_;
    std::normal_distribution<double> noise_;
    Vector<2> torque_ = Vector<2>::Zero();
    bool first_ = true;
};

}  // namespace pendulum
