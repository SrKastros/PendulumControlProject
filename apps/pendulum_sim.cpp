/**
 * @file pendulum_sim.cpp
 * @brief Command-line simulation of the single pendulum under any of its controllers.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/simulation.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr const char* kUsage =
    "Usage: pendulum_sim [options]\n"
    "  --controller NAME  pid, mpc, neural, swingup, or all to compare them (default mpc)\n"
    "  --start DEG        Starting angle from upright (default 20; 180 hangs down)\n"
    "  --duration S       Simulated time (default 5)\n"
    "  --rig FILE         Rig parameters (default hardware/generated/plant_parameters.json)\n"
    "  --policy FILE      Neural network weights (default config/policy.json)\n"
    "  --torque NM        Motor torque limit (default from the rig file)\n"
    "  --csv FILE         Write time, angle, rate and torque of a single controller\n"
    "  --help             Show this text\n";

struct Arguments {
    std::string controller = "mpc";
    double start = 20.0;
    double duration = 5.0;
    std::optional<double> torque;
    std::string rig = PENDULUM_RIG_FILE;
    std::string policy = PENDULUM_POLICY_FILE;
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
        } else if (name == "--policy") {
            result.policy = value;
        } else if (name == "--csv") {
            result.csv = value;
        } else {
            throw std::invalid_argument("unknown option: " + name);
        }
    }
    return result;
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

/// What one simulated run achieved.
struct Result {
    bool upright = false;      ///< Within one degree at the end.
    double settling = 0.0;     ///< Time after which the error stays within one degree [s].
    double final_error = 0.0;  ///< Angle error at the end [deg].
    double peak_torque = 0.0;  ///< Largest torque [N m].
    double peak_speed = 0.0;   ///< Largest speed [rad/s].
    double longest = 0.0;      ///< Longest controller call [us].
};

void writeCsv(const std::string& path, const std::vector<Sample<2, 1>>& samples) {
    std::ofstream file(path);
    file << "time_s,angle_rad,rate_rad_s,torque_nm\n";
    for (const auto& sample : samples) {
        file << sample.time << ',' << sample.state(0) << ',' << sample.state(1) << ','
             << sample.torque(0) << '\n';
    }
    file.close();
    if (!file) {
        throw std::runtime_error("could not write " + path);
    }
}

Result simulateOne(const std::string& name, const Rig& rig, const Arguments& arguments) {
    const SinglePendulum model(rig.pendulum);
    SimulationOptions<2, 1> options;
    options.duration = arguments.duration;
    options.limits = rig.torque_limits;

    ControllerOptions tuning;
    tuning.period = options.period;
    tuning.policy_file = arguments.policy;
    tuning.swing_torque = std::min(tuning.swing_torque, rig.torque_limits.max(0));
    const auto controller = makeController(name, rig, tuning);
    TimedController timed(*controller);
    const auto samples =
        simulate(model, timed, Vector<2>(kPi + arguments.start * kDegree, 0.0), options);

    Result result;
    for (const auto& sample : samples) {
        if (std::abs(wrapAngle(sample.state(0) - kPi)) > kDegree) {
            result.settling = sample.time + options.period;
        }
        result.peak_torque = std::max(result.peak_torque, std::abs(sample.torque(0)));
        result.peak_speed = std::max(result.peak_speed, std::abs(sample.state(1)));
    }
    result.upright = result.settling < samples.back().time;
    result.final_error = wrapAngle(samples.back().state(0) - kPi) / kDegree;
    result.longest = timed.longest();
    if (!arguments.csv.empty()) {
        writeCsv(arguments.csv, samples);
    }
    return result;
}

int run(const Arguments& arguments) {
    Rig rig = loadRig(arguments.rig);
    if (arguments.torque) {
        rig.torque_limits.max << *arguments.torque;
    }
    const bool all = arguments.controller == "all";
    if (all && !arguments.csv.empty()) {
        throw std::invalid_argument("--csv needs a single controller");
    }

    std::cout
        << "Start " << arguments.start << " deg from upright, torque limit "
        << rig.torque_limits.max(0) << " N m, speed limit " << rig.velocity_limit << " rad/s\n\n"
        << "controller  upright  settling  final error  peak torque  peak speed  longest call\n"
        << std::fixed;
    bool every_run_upright = true;
    for (const std::string& name :
         all ? controllerNames() : std::vector<std::string>{arguments.controller}) {
        const Result r = simulateOne(name, rig, arguments);
        every_run_upright = every_run_upright && r.upright;
        std::cout << std::left << std::setw(12) << name << std::setw(9)
                  << (r.upright ? "yes" : "no") << std::right << std::setprecision(2)
                  << std::setw(6) << r.settling << " s" << std::setw(9) << r.final_error << " deg"
                  << std::setw(9) << r.peak_torque << " N m" << std::setw(6) << r.peak_speed
                  << " rad/s" << std::setprecision(0) << std::setw(11) << r.longest << " us\n";
    }
    return every_run_upright ? EXIT_SUCCESS : EXIT_FAILURE;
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
