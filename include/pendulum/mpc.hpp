/**
 * @file mpc.hpp
 * @brief Linear model predictive control with torque limits.
 */
#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

#include "pendulum/box_qp.hpp"
#include "pendulum/controller.hpp"
#include "pendulum/linear_model.hpp"

namespace pendulum {

/**
 * @brief Model predictive controller around an equilibrium.
 *
 * Each period it minimises
 * \f[ \sum_{k=0}^{N-1}\left(x_k^\top Q x_k + v_k^\top R v_k\right) + x_N^\top P x_N \f]
 * over N future torques that respect the motor limits, and applies the first. P is the Riccati
 * solution, so away from the limits the controller equals the infinite-horizon LQR.
 *
 * A constant torque error, such as an unbalanced link, would leave a steady
 * angle error. The controller estimates it from the difference between the predicted and measured
 * state and plans with \f$v = u + \hat d\f$, which removes that error.
 *
 * compute() allocates no memory.
 *
 * @tparam NX Number of states.
 * @tparam NU Number of motors.
 * @tparam N  Horizon in control periods.
 */
template <int NX, int NU, int N>
class MpcController final : public Controller<NX, NU> {
  public:
    static constexpr int kVariables = NU * N;  ///< Size of the optimisation problem.

    /**
     * @param model  Discrete-time model for the period at which compute() is called.
     * @param cost   Weights Q and R.
     * @param target Equilibrium to hold.
     * @param limits Torque limits.
     * @param disturbance_gain Share of each prediction error added to the disturbance estimate,
     *                         in [0, 1). Zero turns the estimate off.
     * @throws std::invalid_argument if the limits or the gain are invalid.
     * @throws std::runtime_error if the Riccati equation has no solution.
     */
    MpcController(const LinearModel<NX, NU>& model, const QuadraticCost<NX, NU>& cost,
                  const Equilibrium<NX, NU>& target, const TorqueLimits<NU>& limits,
                  double disturbance_gain = 0.05)
        : model_(model), target_(target), limits_(limits) {
        limits_.validate();
        if (!(disturbance_gain >= 0.0 && disturbance_gain < 1.0)) {
            throw std::invalid_argument("disturbance_gain must be in [0, 1)");
        }
        estimator_gain_ =
            disturbance_gain * (model.b.transpose() * model.b).inverse() * model.b.transpose();
        condense(cost);
        reset();
    }

    Vector<NU> compute(const Vector<NX>& state) override {
        const Vector<NX> error = stateError<NX>(state, target_.state);
        updateDisturbance(error);

        const Vector<NU> lower = -limits_.max - target_.input + disturbance_;
        const Vector<NU> upper = limits_.max - target_.input + disturbance_;
        const Vector<kVariables> gradient = gradient_map_ * error;
        const BoxQpResult<kVariables> result =
            solveBoxQp<kVariables>(hessian_, gradient, lower.template replicate<N, 1>(),
                                   upper.template replicate<N, 1>(), plan_);
        converged_ = result.converged;

        const Vector<NU> planned = result.solution.template head<NU>();
        // Start the next solve from this plan, moved one period ahead.
        plan_.template head<kVariables - NU>() = result.solution.template tail<kVariables - NU>();
        plan_.template tail<NU>().setZero();
        predicted_ = model_.a * error + model_.b * planned;
        has_prediction_ = true;
        return limits_.clamp(target_.input + planned - disturbance_);
    }

    void reset() override {
        plan_.setZero();
        predicted_.setZero();
        disturbance_.setZero();
        has_prediction_ = false;
        converged_ = true;
    }

    /// Estimated constant torque error [N m].
    const Vector<NU>& disturbance() const { return disturbance_; }

    /// False if the last solve stopped early. Its torque still respects the limits.
    bool converged() const { return converged_; }

  private:
    static_assert(N >= 2, "the horizon needs at least two periods");
    static constexpr int kStackedStates = NX * N;  ///< Length of all predicted states.

    /// Eliminates the states, leaving a cost in the torques: 1/2 z'Hz + (F x0)'z.
    void condense(const QuadraticCost<NX, NU>& cost) {
        Eigen::MatrixXd free_response(kStackedStates, NX);
        Eigen::MatrixXd forced_response = Eigen::MatrixXd::Zero(kStackedStates, kVariables);
        Eigen::MatrixXd state_weight = Eigen::MatrixXd::Zero(kStackedStates, kStackedStates);
        Eigen::MatrixXd input_weight = Eigen::MatrixXd::Zero(kVariables, kVariables);
        Matrix<NX, NX> power = Matrix<NX, NX>::Identity();
        for (Eigen::Index lag = 0; lag < N; ++lag) {
            const Matrix<NX, NU> response = power * model_.b;
            for (Eigen::Index row = lag; row < N; ++row) {
                forced_response.block<NX, NU>(NX * row, NU * (row - lag)) = response;
            }
            power = model_.a * power;
            free_response.block<NX, NX>(NX * lag, 0) = power;
            state_weight.block<NX, NX>(NX * lag, NX * lag) = cost.q;
            input_weight.block<NU, NU>(NU * lag, NU * lag) = cost.r;
        }
        state_weight.bottomRightCorner<NX, NX>() = solveDare(model_, cost);

        const Eigen::MatrixXd weighted = forced_response.transpose() * state_weight;
        const Eigen::MatrixXd hessian = weighted * forced_response + input_weight;
        hessian_ = 0.5 * (hessian + hessian.transpose());
        gradient_map_ = weighted * free_response;
    }

    void updateDisturbance(const Vector<NX>& error) {
        if (!has_prediction_) {
            return;
        }
        disturbance_ += estimator_gain_ * stateError<NX>(error, predicted_);
        disturbance_ = limits_.clamp(disturbance_);
    }

    LinearModel<NX, NU> model_;
    Equilibrium<NX, NU> target_;
    TorqueLimits<NU> limits_;
    Matrix<NU, NX> estimator_gain_;
    Matrix<kVariables, kVariables> hessian_;
    Matrix<kVariables, NX> gradient_map_;
    Vector<kVariables> plan_;
    Vector<NX> predicted_;
    Vector<NU> disturbance_;
    bool has_prediction_ = false;
    bool converged_ = true;
};

}  // namespace pendulum
