/**
 * @file pendulum_sim.cpp
 * @brief Command-line simulation of the single pendulum under PID or MPC.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/mpc.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/simulation.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr const char* kUsage =
    "Usage: pendulum_sim [options]\n"
    "  --controller pid|mpc  Controller to run (default mpc)\n"
    "  --start DEG           Starting angle from upright (default 20)\n"
    "  --duration S          Simulated time (default 5)\n"
    "  --rig FILE            Rig parameters (default config/plant_parameters.json)\n"
    "  --torque NM           Motor torque limit (default from the rig file)\n"
    "  --csv FILE            Write time, angle, rate and torque\n"
    "  --help                Show this text\n";

struct Arguments {
    std::string controller = "mpc";
    double start = 20.0;
    double duration = 5.0;
    std::optional<double> torque;
    std::string rig = PENDULUM_RIG_FILE;
    std::string csv;
    bool help = false;
};

double parseNumber(const std::string& name, const std::string& text) {
    std::size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size() || !std::isfinite(value)) {
        throw std::invalid_argument(name + " needs a number, got '" + text + "'");
    }
    return value;
}

Arguments parse(const std::vector<std::string>& words) {
    Arguments result;
    for (std::size_t i = 0; i < words.size(); ++i) {
        const std::string& name = words[i];
        if (name == "--help") {
            result.help = true;
            return result;
        }
        if (i + 1 == words.size()) {
            throw std::invalid_argument("unknown option or missing value: " + name);
        }
        const std::string& value = words[++i];
        if (name == "--controller") {
            result.controller = value;
        } else if (name == "--start") {
            result.start = parseNumber(name, value);
        } else if (name == "--duration") {
            result.duration = parseNumber(name, value);
        } else if (name == "--torque") {
            result.torque = parseNumber(name, value);
        } else if (name == "--rig") {
            result.rig = value;
        } else if (name == "--csv") {
            result.csv = value;
        } else {
            throw std::invalid_argument("unknown option: " + name);
        }
    }
    return result;
}

std::unique_ptr<Controller<2, 1>> makeController(const std::string& name,
                                                 const SinglePendulum& model,
                                                 const Equilibrium<2, 1>& target,
                                                 const TorqueLimits<1>& limits, double period) {
    const LinearModel<2, 1> linear = model.linearize(target);
    if (name == "pid") {
        return std::make_unique<PidController>(designPid(linear, {12.0, 0.9, 2.0}), target, limits,
                                               period);
    }
    if (name == "mpc") {
        QuadraticCost<2, 1> cost;
        cost.q = Vector<2>(10.0, 0.1).asDiagonal();
        cost.r << 1.0;
        return std::make_unique<MpcController<2, 1, 50>>(discretize(linear, period), cost, target,
                                                         limits);
    }
    throw std::invalid_argument("controller must be pid or mpc, got '" + name + "'");
}

/// Forwards to another controller and records its longest call.
class TimedController final : public Controller<2, 1> {
  public:
    explicit TimedController(Controller<2, 1>& inner) : inner_(inner) {}

    Vector<1> compute(const Vector<2>& state) override {
        const auto begin = std::chrono::steady_clock::now();
        const Vector<1> torque = inner_.compute(state);
        const std::chrono::duration<double, std::micro> elapsed =
            std::chrono::steady_clock::now() - begin;
        longest_ = std::max(longest_, elapsed.count());
        return torque;
    }

    void reset() override { inner_.reset(); }

    /// Longest call so far [us].
    double longest() const { return longest_; }

  private:
    Controller<2, 1>& inner_;
    double longest_ = 0.0;
};

int run(const Arguments& arguments) {
    const Rig rig = loadRig(arguments.rig);
    const SinglePendulum model(rig.pendulum);
    const Equilibrium<2, 1> upright = model.equilibriumAt(kPi);
    SimulationOptions<2, 1> options;
    options.duration = arguments.duration;
    options.limits = rig.torque_limits;
    if (arguments.torque) {
        options.limits.max << *arguments.torque;
    }

    const auto controller =
        makeController(arguments.controller, model, upright, options.limits, options.period);
    TimedController timed(*controller);
    const auto samples = simulate(
        model, timed, Vector<2>(upright.state(0) + arguments.start * kDegree, 0.0), options);

    // Settled once the error stays within one degree until the end.
    double settled = 0.0;
    double peak_torque = 0.0;
    double peak_speed = 0.0;
    for (const auto& sample : samples) {
        if (std::abs(wrapAngle(sample.state(0) - kPi)) > kDegree) {
            settled = sample.time + options.period;
        }
        peak_torque = std::max(peak_torque, std::abs(sample.torque(0)));
        peak_speed = std::max(peak_speed, std::abs(sample.state(1)));
    }
    const bool stable = settled < samples.back().time;

    std::cout << "Controller:    " << arguments.controller << "\n"
              << "Upright held:  " << (stable ? "yes" : "no") << "\n";
    if (stable) {
        std::cout << "Settling time: " << settled << " s (to 1 degree)\n";
    }
    std::cout << "Final error:   " << wrapAngle(samples.back().state(0) - kPi) / kDegree << " deg\n"
              << "Peak torque:   " << peak_torque << " N m\n"
              << "Peak speed:    " << peak_speed << " rad/s (rig limit " << rig.velocity_limit
              << ")\n"
              << "Longest step:  " << timed.longest() << " us on this computer\n";

    if (!arguments.csv.empty()) {
        std::ofstream file(arguments.csv);
        file << "time_s,angle_rad,rate_rad_s,torque_nm\n";
        for (const auto& sample : samples) {
            file << sample.time << ',' << sample.state(0) << ',' << sample.state(1) << ','
                 << sample.torque(0) << '\n';
        }
        file.close();
        if (!file) {
            throw std::runtime_error("could not write " + arguments.csv);
        }
    }
    return stable ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Arguments arguments = parse({argv + 1, argv + argc});
        if (arguments.help) {
            std::cout << kUsage;
            return EXIT_SUCCESS;
        }
        return run(arguments);
    } catch (const std::exception& error) {
        std::cerr << "pendulum_sim: " << error.what() << "\n" << kUsage;
        return 2;
    }
}
