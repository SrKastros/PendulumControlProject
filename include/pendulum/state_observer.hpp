/**
 * @file state_observer.hpp
 * @brief Estimates angles and speeds from the two encoders and the motor torque.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"

namespace pendulum {

/// Expected errors that set how far the observer trusts the encoders over the model.
struct ObserverNoise {
    double angle = 0.0012;      ///< Encoder noise, RMS [rad].
    double acceleration = 0.8;  ///< Unmodelled acceleration, density [rad/s^2/sqrt(Hz)].
};

/**
 * @brief Kalman filter with a constant gain and the full nonlinear model as its prediction.
 *
 * Differences of noisy encoder readings make a poor speed: a low-pass filter that calms them adds a
 * delay, which this fast pendulum does not forgive. The observer knows the torque and the
 * equations, so it predicts each step and corrects the prediction by a share of the encoder error.
 */
class StateObserver {
  public:
    /**
     * @param model  Pendulum model.
     * @param period Time between updates [s].
     * @param noise  Expected errors.
     */
    StateObserver(const DoublePendulum& model, double period, const ObserverNoise& noise = {});

    /// Starts again at measured angles with zero speed.
    void reset(const Vector<2>& angles);

    /**
     * @brief Moves one period ahead and takes in new readings.
     * @param angles Measured absolute angles [rad].
     * @param torque Motor torque since the last update [N m].
     * @return Estimated state.
     */
    const Vector<4>& update(const Vector<2>& angles, double torque);

    /// Latest estimate.
    const Vector<4>& state() const { return state_; }

  private:
    DoublePendulum model_;
    double period_;
    Matrix<4, 2> gain_;
    Vector<4> state_ = Vector<4>::Zero();
};

}  // namespace pendulum
