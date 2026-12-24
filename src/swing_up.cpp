#include "pendulum/swing_up.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <stdexcept>
#include <thread>
#include <utility>

#include "pendulum/integrator.hpp"
#include "pendulum/linear_model.hpp"
#include "validation.hpp"

namespace pendulum {
namespace {

using State = Vector<4>;

constexpr const char* kFormat = "pendulum-swing-up-1";
constexpr double kArrival = 0.05;  // Largest error of each planned state at the end.

/// Second-order discretisation of the model along a motion. Fast, and accurate at 2 ms.
LinearModel<4, 1> stepModel(const DoublePendulum& model, const State& state, double torque,
                            double period) {
    const LinearModel<4, 1> c = model.linearize(state, Vector<1>(torque));
    const Matrix<4, 4> half = 0.5 * period * c.a;
    LinearModel<4, 1> d;
    d.a = Matrix<4, 4>::Identity() + period * c.a * (Matrix<4, 4>::Identity() + half);
    d.b = period * (Matrix<4, 4>::Identity() + half) * c.b;
    return d;
}

/// Tracking cost: full torque costs as much as 10 degrees or 2 rad/s.
QuadraticCost<4, 1> trackingCost() {
    QuadraticCost<4, 1> cost;
    cost.q = State(33.0, 33.0, 0.25, 0.25).asDiagonal();
    cost.r << 100.0;
    return cost;
}

/// Optimal control from hanging to one of the four ways of standing upright.
class Search {
  public:
    Search(const DoublePendulum& model, double limit, const SwingUpSearch& options)
        : model_(model),
          options_(options),
          limit_(options.torque_share * limit),
          torque_weight_(options.period / (limit * limit)),
          steps_(static_cast<std::size_t>(std::lround(options.duration / options.period))) {
        const auto upright = DoublePendulum::upright();
        const auto discrete =
            discretize(model.linearize(upright.state, upright.input), options.period);
        final_weight_ = 300.0 * options.period * solveDare(discrete, trackingCost());
    }

    struct Motion {
        std::vector<State> states;
        std::vector<double> torques;
        double cost = 0.0;
        State error = State::Zero();
    };

    Motion attempt(unsigned seed) const {
        std::mt19937 generator(seed);
        std::uniform_real_distribution<double> uniform(0.0, 1.0);
        const double rate = 3.0 + 6.0 * uniform(generator);
        const double phase = 2.0 * kPi * uniform(generator);
        const State goal(uniform(generator) < 0.5 ? kPi : -kPi,
                         uniform(generator) < 0.5 ? kPi : -kPi, 0.0, 0.0);
        Motion motion;
        motion.torques.resize(steps_);
        for (std::size_t k = 0; k < steps_; ++k) {
            const double time = static_cast<double>(k) * options_.period;
            motion.torques[k] = 0.6 * limit_ * std::sin(rate * time + phase);
        }
        simulate(motion, goal);
        improve(motion, goal);
        return motion;
    }

  private:
    struct Slope {
        State gradient = State::Zero();
        State curvature = State::Zero();
    };

    /// Cost of being in a state: speed, cable travel and a little for any motion.
    double stateCost(const State& x, Slope* slope = nullptr) const {
        double cost = 0.0;
        const auto penalise = [&](int i, double excess, double weight) {
            const double sign = excess > 0.0 ? 1.0 : -1.0;
            cost += weight * excess * excess;
            if (slope != nullptr) {
                slope->gradient(i) += 2.0 * weight * std::abs(excess) * sign;
                slope->curvature(i) += 2.0 * weight;
            }
        };
        const auto beyond = [](double value, double limit) {
            return value > limit ? value - limit : value < -limit ? value + limit : 0.0;
        };
        const double t = options_.period;
        penalise(2, x(2), 1e-4 * t);
        penalise(3, x(3), 1e-4 * t);
        if (const double over = beyond(x(2), options_.shoulder_speed); over != 0.0) {
            penalise(2, over, 5.0 * t);
        }
        if (const double over = beyond(x(0), options_.shoulder_travel); over != 0.0) {
            penalise(0, over, 1000.0 * t);
        }
        return cost;
    }

    void simulate(Motion& motion, const State& goal) const {
        motion.states.assign(steps_ + 1, State::Zero());
        motion.cost = 0.0;
        for (std::size_t k = 0; k < steps_; ++k) {
            advance(motion, k);
        }
        finish(motion, goal);
    }

    void advance(Motion& motion, std::size_t k) const {
        const double u = motion.torques[k];
        motion.cost += torque_weight_ * u * u + stateCost(motion.states[k]);
        motion.states[k + 1] = rk4Step(model_, motion.states[k], Vector<1>(u), options_.period);
    }

    void finish(Motion& motion, const State& goal) const {
        motion.error = motion.states.back() - goal;
        motion.cost += motion.error.dot(final_weight_ * motion.error);
    }

    /// Differential dynamic programming with clamped torques (Tassa et al., 2014).
    void improve(Motion& motion, const State& goal) const {
        constexpr int kMostRounds = 250;
        std::vector<double> change(steps_);
        std::vector<Matrix<1, 4>> gain(steps_);
        double damping = 1e-6;
        for (int round = 0; round < kMostRounds && damping < 1e6; ++round) {
            State slope = 2.0 * final_weight_ * motion.error;
            Matrix<4, 4> curvature = 2.0 * final_weight_;
            for (std::size_t k = steps_; k-- > 0;) {
                const double u = motion.torques[k];
                const auto [a, b] = stepModel(model_, motion.states[k], u, options_.period);
                Slope here;
                stateCost(motion.states[k], &here);
                const State q_x = here.gradient + a.transpose() * slope;
                const double q_u = 2.0 * torque_weight_ * u + b.dot(slope);
                const double q_uu = 2.0 * torque_weight_ + b.dot(curvature * b) + damping;
                const Matrix<1, 4> q_ux = b.transpose() * curvature * a;
                Matrix<4, 4> q_xx = a.transpose() * curvature * a;
                q_xx.diagonal() += here.curvature;

                const double wanted = u - q_u / q_uu;
                const bool clamped = std::abs(wanted) >= limit_;
                change[k] = std::clamp(wanted, -limit_, limit_) - u;
                gain[k] = clamped ? Matrix<1, 4>::Zero().eval() : (-q_ux / q_uu).eval();
                slope = q_x + gain[k].transpose() * (q_uu * change[k] + q_u) +
                        q_ux.transpose() * change[k];
                const Matrix<4, 4> next = q_xx + gain[k].transpose() * q_uu * gain[k] +
                                          gain[k].transpose() * q_ux + q_ux.transpose() * gain[k];
                curvature = 0.5 * (next + next.transpose());
            }

            bool improved = false;
            bool settled = false;
            for (double share = 1.0; share > 1e-3 && !improved; share *= 0.5) {
                Motion trial;
                trial.states.assign(steps_ + 1, State::Zero());
                trial.torques.resize(steps_);
                for (std::size_t k = 0; k < steps_; ++k) {
                    const State off = trial.states[k] - motion.states[k];
                    trial.torques[k] =
                        std::clamp(motion.torques[k] + share * change[k] + (gain[k] * off).value(),
                                   -limit_, limit_);
                    advance(trial, k);
                }
                finish(trial, goal);
                if (trial.cost < motion.cost) {
                    settled = motion.cost - trial.cost < 1e-6 * motion.cost;
                    motion = std::move(trial);
                    improved = true;
                }
            }
            if (settled) {
                return;
            }
            damping = improved ? std::max(1e-6, damping / 3.0) : damping * 10.0;
        }
    }

    const DoublePendulum& model_;
    SwingUpSearch options_;
    double limit_;
    double torque_weight_;
    std::size_t steps_;
    Matrix<4, 4> final_weight_;
};

bool arrives(const State& end) {
    return stateError<4>(end, DoublePendulum::upright().state).cwiseAbs().maxCoeff() < kArrival;
}

}  // namespace

SwingUpPlan::SwingUpPlan(const DoublePendulum& model, double period, std::vector<double> torques)
    : period_(period), torques_(std::move(torques)) {
    detail::requirePositive(period, "swing-up period");
    states_.reserve(torques_.size() + 1);
    states_.push_back(State::Zero());
    for (const double torque : torques_) {
        states_.push_back(rk4Step(model, states_.back(), Vector<1>(torque), period));
    }
    if (!arrives(states_.back())) {
        throw std::invalid_argument(
            "the swing-up plan does not bring this rig upright; run plan_swing_up");
    }

    const auto cost = trackingCost();
    const auto upright = DoublePendulum::upright();
    Matrix<4, 4> value =
        solveDare(discretize(model.linearize(upright.state, upright.input), period), cost);
    gains_.resize(torques_.size());
    for (std::size_t k = torques_.size(); k-- > 0;) {
        const auto linear = stepModel(model, states_[k], torques_[k], period);
        gains_[k] = lqrGain(linear, cost, value);
        const Matrix<4, 4> closed = linear.a - linear.b * gains_[k];
        const Matrix<4, 4> next = cost.q + gains_[k].transpose() * cost.r * gains_[k] +
                                  closed.transpose() * value * closed;
        value = 0.5 * (next + next.transpose());
    }
}

SwingUpPlan SwingUpPlan::search(const DoublePendulum& model, const TorqueLimits<1>& limits,
                                const SwingUpSearch& options) {
    limits.validate();
    const Search search(model, limits.max(0), options);
    std::vector<std::optional<Search::Motion>> found(static_cast<std::size_t>(options.attempts));
    std::atomic<std::size_t> next{0};
    {
        std::vector<std::jthread> workers;
        for (unsigned i = 0; i < std::max(1U, std::thread::hardware_concurrency()); ++i) {
            workers.emplace_back([&] {
                for (std::size_t n = next++; n < found.size(); n = next++) {
                    Search::Motion motion = search.attempt(options.seed + static_cast<unsigned>(n));
                    if (arrives(motion.states.back())) {
                        found[n] = std::move(motion);
                    }
                }
            });
        }
    }
    const Search::Motion* best = nullptr;
    for (const auto& motion : found) {
        if (motion && (best == nullptr || motion->cost < best->cost)) {
            best = &*motion;
        }
    }
    if (best == nullptr) {
        throw std::runtime_error("no swing-up found; try a longer duration or more attempts");
    }
    return {model, options.period, best->torques};
}

SwingUpPlan SwingUpPlan::load(const std::string& path, const DoublePendulum& model) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open swing-up file " + path);
    }
    try {
        const nlohmann::json json = nlohmann::json::parse(file);
        if (json.at("format").get<std::string>() != kFormat) {
            throw std::runtime_error("unknown format");
        }
        return {model, json.at("period").get<double>(),
                json.at("torques").get<std::vector<double>>()};
    } catch (const std::exception& error) {
        throw std::runtime_error("swing-up file " + path + ": " + error.what());
    }
}

void SwingUpPlan::save(const std::string& path) const {
    const nlohmann::json json = {{"note", "Written by plan_swing_up. Do not edit by hand."},
                                 {"format", kFormat},
                                 {"period", period_},
                                 {"torques", torques_}};
    std::ofstream file(path);
    file << json.dump() << '\n';
    file.close();
    if (!file) {
        throw std::runtime_error("could not write " + path);
    }
}

SettleController::SettleController(const DoublePendulum& model, const TorqueLimits<1>& limits,
                                   double period)
    : limits_(limits), period_(period), friction_(model.parameters().upper.coulomb_friction) {
    limits_.validate();
    const auto hanging = discretize(model.linearize(State::Zero(), Vector<1>::Zero()), period);
    const auto cost = trackingCost();
    gain_ = lqrGain(hanging, cost, solveDare(hanging, cost));
}

Vector<1> SettleController::compute(const Vector<4>& state) {
    constexpr double kDamping = 0.02;    // [N m s/rad]
    constexpr double kSpring = 0.05;     // [N m/rad]
    constexpr double kSmall = 0.5;       // Angles for which the linear controller is right [rad].
    constexpr double kHanging = 0.05;    // Angle that counts as hanging [rad].
    constexpr double kStillSpeed = 0.3;  // Speed that counts as still [rad/s].
    constexpr double kFullFriction = 0.01;  // Torque from which all dry friction is added [N m].

    // Full turns count for the shoulder, but not for the lower link, which has no cable.
    const Vector<4> error(state(0), wrapAngle(state(1)), state(2), state(3));
    const double angle = error.head<2>().cwiseAbs().maxCoeff();
    const bool still = angle < kHanging && state.tail<2>().cwiseAbs().maxCoeff() < kStillSpeed;
    still_ = still ? still_ + 1 : 0;
    if (angle > kSmall) {
        return limits_.clamp(Vector<1>(-kSpring * error(0) - kDamping * state(2)));
    }
    const double torque = -(gain_ * error).value();
    return limits_.clamp(Vector<1>(torque + friction_ * std::tanh(torque / kFullFriction)));
}

bool SettleController::settled() const {
    constexpr double kStillTime = 0.3;  // [s]
    return still_ * period_ >= kStillTime;
}

SwingUpController::SwingUpController(const DoublePendulum& model, SwingUpPlan plan,
                                     std::unique_ptr<Controller<4, 1>> balance,
                                     const TorqueLimits<1>& limits)
    : plan_(std::move(plan)),
      balance_(std::move(balance)),
      limits_(limits),
      settle_(model, limits, plan_.period()) {
    if (!balance_) {
        throw std::invalid_argument("balance controller must not be empty");
    }
}

Vector<1> SwingUpController::compute(const Vector<4>& state) {
    constexpr double kCatch = 0.10;      // Angle at which balancing starts directly [rad].
    constexpr double kCatchSpeed = 1.0;  // [rad/s]
    constexpr double kFallen = 0.8;      // Angle from upright that counts as a fall [rad].
    constexpr double kOffPlan = 1.2;     // Angle from the plan that ends an attempt [rad].

    const Vector<4> error = stateError<4>(state, DoublePendulum::upright().state);
    const double angle = error.head<2>().cwiseAbs().maxCoeff();
    const double speed = state.tail<2>().cwiseAbs().maxCoeff();

    if (phase_ == SwingUpPhase::Balancing && angle > kFallen) {
        settle();
    }
    if (phase_ == SwingUpPhase::Settling) {
        if (angle < kCatch && speed < kCatchSpeed) {
            phase_ = SwingUpPhase::Balancing;
            balance_->reset();
        } else {
            return calm(state);
        }
    }
    if (phase_ == SwingUpPhase::Swinging) {
        const Vector<4> off = stateError<4>(state, plan_.state(step_));
        if (off.head<2>().cwiseAbs().maxCoeff() > kOffPlan) {
            settle();
            return calm(state);
        }
        const double torque = plan_.torque(step_) - (plan_.gain(step_) * off).value();
        if (++step_ == plan_.size()) {
            phase_ = SwingUpPhase::Balancing;
            balance_->reset();
        }
        return limits_.clamp(Vector<1>(torque));
    }
    return balance_->compute(state);
}

void SwingUpController::settle() {
    phase_ = SwingUpPhase::Settling;
    step_ = 0;
    settle_.reset();
}

Vector<1> SwingUpController::calm(const Vector<4>& state) {
    const Vector<1> torque = settle_.compute(state);
    if (settle_.settled()) {
        phase_ = SwingUpPhase::Swinging;
    }
    return torque;
}

void SwingUpController::reset() {
    settle();
    balance_->reset();
}

}  // namespace pendulum
