/**
 * @file taller.cpp
 * @brief Compara seis leyes de control en el simulador matemático.
 */
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/simulation.hpp"
#include "pendulum/tour.hpp"

namespace {

using namespace pendulum;
using nlohmann::json;

/// Ejemplo autónomo. El controlador de seguimiento ya suma el par de la referencia y satura.
/// Sin estimador de perturbaciones, como en la clase 4. La linealización de C++ conserva b.
class Lqr final : public FeedbackLaw {
  public:
    Lqr(const Rig& rig, double period)
        : model_(rig.pendulum),
          cost_(trackingCost(model_, rig.torque_limits, kTrackingBandwidth)),
          period_(period) {}

    Vector<2> correction(const TrackingProblem& problem) override {
        const auto local = model_.linearize(problem.reference.state(), problem.feedforward);
        const auto discrete = discretize(local, period_);
        const auto gain = lqrGain(discrete, cost_, solveDare(discrete, cost_));
        return -gain * problem.error;
    }

  private:
    DoublePendulum model_;
    QuadraticCost<4, 2> cost_;
    double period_;
};

/// Contraprueba del modelo. No comparar la derivada de tanh con la matriz que la omite.
void verify(DoublePendulumParameters parameters) {
    const DoublePendulum plant(parameters);
    Reference pose;
    pose.angle << kPi / 2, -kPi / 2;
    const auto hold = plant.inverse(pose);
    if (plant.derivative(pose.state(), hold).norm() > 1e-10 ||
        plant.massMatrix(0).determinant() <= 0.0) {
        throw std::runtime_error("Equilibrio o matriz de masa incorrectos");
    }
    const Vector<4> x(0.7, -0.3, 2.4, -1.2);
    const Vector<2> torque(0.09, -0.02);
    const Vector<4> dx = plant.derivative(x, torque);
    constexpr double step = 1e-6;
    const double power = (plant.energy(x + step * dx) - plant.energy(x - step * dx)) / (2 * step);
    if (std::abs(power - plant.power(x, torque)) > 1e-8) {
        throw std::runtime_error("El balance de potencia no cierra");
    }
    parameters.upper.coulomb_friction = 0.0;
    parameters.lower.coulomb_friction = 0.0;
    const DoublePendulum smooth(parameters);
    for (const Vector<4>& point : {x, Vector<4>(kPi, kPi, 0, 0)}) {
        const auto exact = smooth.linearize(point, torque);
        const auto numeric = numericalLinearization(smooth, {point, torque});
        if ((exact.a - numeric.a).norm() > 1e-6 || (exact.b - numeric.b).norm() > 1e-6) {
            throw std::runtime_error("Los jacobianos no coinciden");
        }
    }
}

json pairOf(const Vector<2>& v) { return {v(0), v(1)}; }

json run(const Rig& rig, const std::string& name, double factor, unsigned seed) {
    auto actual = rig.pendulum;
    for (auto* link : {&actual.upper, &actual.lower}) {
        link->mass *= factor;
        link->com_inertia *= factor;
        link->viscous_friction *= factor;
        link->coulomb_friction *= factor;
    }

    SimulationOptions options;
    options.duration = kTourLength;
    options.limits = rig.torque_limits;
    options.delay_periods = 1;
    options.script = [&options](double time, ReferenceGenerator& generator) {
        followTour(time, options.period, generator);
    };
    const DoublePendulum nominal(rig.pendulum);
    std::unique_ptr<Controller> law;
    if (name == "lqr") {
        law = std::make_unique<TrackingController>(nominal,
                                                   std::make_unique<Lqr>(rig, options.period),
                                                   options.limits, options.period, 0.0);
    } else {
        law = makeController(name, rig,
                             {options.period, PENDULUM_POLICY_FILE, PENDULUM_RL_POLICY_FILE});
    }
    EncoderModel encoders;
    encoders.ratio = rig.gear_ratio;
    encoders.seed = seed;
    EncoderFeedback feedback(*law, nominal, options.period, encoders);
    const auto trace = simulate(DoublePendulum(actual), feedback, Vector<4>::Zero(), options);

    Vector<2> peak = Vector<2>::Zero();
    Vector<2> end = Vector<2>::Zero();
    Vector<2> torque = Vector<2>::Zero();
    for (const auto& row : trace) {
        const Vector<2> error =
            (row.state.head<2>() - row.reference.angle).cwiseAbs() * (180 / kPi);
        if (!row.state.allFinite() || !error.allFinite() || !row.torque.allFinite()) {
            throw std::runtime_error("La traza tiene valores no finitos");
        }
        peak = peak.cwiseMax(error);
        torque = torque.cwiseMax(row.torque.cwiseAbs());
        if (row.time > trace.back().time - 0.5) {
            end = end.cwiseMax(error);
        }
    }
    if ((torque - options.limits.max).maxCoeff() > 1e-12) {
        throw std::runtime_error("Se rebasó el límite de par");
    }
    return {{"error", pairOf(peak)}, {"final", pairOf(end)}, {"torque", pairOf(torque)}};
}

}  // namespace

int main() {
    const auto rig = loadRig(PENDULUM_RIG_FILE);
    verify(rig.pendulum);
    const DoublePendulum nominal(rig.pendulum);
    json result;
    result["length"] = {rig.pendulum.upper_length, rig.lower_length};
    result["gravity"] = pairOf(nominal.gravityTorque());
    result["h"] = nominal.massMatrix(0)(0, 1);
    auto names = controllerNames();
    names.emplace_back("lqr");
    for (const auto& name : names) {
        for (const double factor : {1.0, 1.2}) {
            for (const unsigned seed : {1u, 7u, 42u}) {
                result["runs"].push_back({{"name", name},
                                          {"factor", factor},
                                          {"seed", seed},
                                          {"metrics", run(rig, name, factor, seed)}});
            }
        }
    }
    std::cout << result.dump(2) << "\n";
}
