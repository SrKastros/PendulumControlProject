/**
 * @file state_observer.hpp
 * @brief Estimates angles and speeds from the two motor encoders and the torques.
 */
#pragma once

#include "pendulum/double_pendulum.hpp"

namespace pendulum {

/// Expected errors that set how far the observer trusts the encoders over the model.
struct ObserverNoise {
    double angle = 0.0004;      ///< Noise of a link angle, RMS: motor encoder over the ratio [rad].
    double acceleration = 1.0;  ///< Unmodelled acceleration, density [rad/s^2/sqrt(Hz)].
    double load = 100.0;        ///< How fast a load changes, density [rad/s^3/sqrt(Hz)].
};

/**
 * @brief Kalman filter with a constant gain and the full nonlinear model as its prediction.
 *
 * Differences of noisy encoder readings make a poor speed: a low-pass filter that calms them adds a
 * delay, which this fast pendulum does not forgive. The observer knows the torque and the
 * equations, so it predicts each step and corrects the prediction by a share of the encoder error.
 *
 * It also estimates the acceleration that the model cannot explain, such as that of an extra
 * weight. Without it a constant load would show up as a constant error of the speed.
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
     * @param angles Measured absolute angles with their full turns [rad].
     * @param torque Torque of each drive at its link since the last update [N m].
     * @return Estimated state.
     */
    const Vector<4>& update(const Vector<2>& angles, const Vector<2>& torque);

    /// Latest estimate.
    const Vector<4>& state() const { return state_; }

    /// Acceleration that the model does not explain [rad/s^2].
    const Vector<2>& unexplained() const { return unexplained_; }

  private:
    DoublePendulum model_;
    double period_;
    Matrix<6, 2> gain_;
    Vector<4> state_ = Vector<4>::Zero();
    Vector<2> unexplained_ = Vector<2>::Zero();
};

}  // namespace pendulum
