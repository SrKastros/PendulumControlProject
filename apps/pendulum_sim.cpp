/**
 * @file pendulum_sim.cpp
 * @brief Command-line simulation of the double pendulum under any of its controllers.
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
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/simulation.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr const char* kUsage =
    "Usage: pendulum_sim [options]\n"
    "  --controller NAME  pid, mpc, neural, or all to compare them (default mpc)\n"
    "  --start DEG        Starting angle of both links from upright (default 180, hanging)\n"
    "  --bend DEG         Extra starting angle of the lower link (default 0)\n"
    "  --duration S       Simulated time (default 8)\n"
    "  --rig FILE         Rig parameters (default hardware/generated/plant_parameters.json)\n"
    "  --plan FILE        Swing-up plan (default config/swing_up.json)\n"
    "  --policy FILE      Neural network weights (default config/policy.json)\n"
    "  --elbow-zero DEG   Error of the elbow encoder's zero (default 0)\n"
    "  --mass FACTOR      Mass of the simulated links relative to the model (default 1)\n"
    "  --csv FILE         Write the motion of a single controller\n"
    "  --help             Show this text\n";

struct Arguments {
    std::string controller = "mpc";
    double start = 180.0;
    double bend = 0.0;
    double duration = 8.0;
    double elbow_zero = 0.0;
    double mass = 1.0;
    std::string rig = PENDULUM_RIG_FILE;
    std::string plan = PENDULUM_SWING_UP_FILE;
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
        } else if (name == "--bend") {
            result.bend = parseNumber(name, value);
        } else if (name == "--elbow-zero") {
            result.elbow_zero = parseNumber(name, value);
        } else if (name == "--mass") {
            result.mass = parseNumber(name, value);
        } else if (name == "--plan") {
            result.plan = value;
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
class TimedController final : public Controller<4, 1> {
  public:
    explicit TimedController(Controller<4, 1>& inner) : inner_(inner) {}

    Vector<1> compute(const Vector<4>& state) override {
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
    Controller<4, 1>& inner_;
    double longest_ = 0.0;
};

/// What one simulated run achieved.
struct Result {
    bool upright = false;        ///< Both links stay close to upright at the end.
    double settling = 0.0;       ///< Time after which they stay there [s].
    double sway = 0.0;           ///< Largest angle error in the last second [deg].
    double peak_torque = 0.0;    ///< Largest torque [N m].
    double peak_speed = 0.0;     ///< Largest shoulder speed [rad/s].
    double furthest_turn = 0.0;  ///< Furthest shoulder angle from hanging [deg].
    double longest = 0.0;        ///< Longest controller call [us].
};

void writeCsv(const std::string& path, const std::vector<Sample<4, 1>>& samples) {
    std::ofstream file(path);
    file << "time_s,upper_rad,lower_rad,upper_rad_s,lower_rad_s,torque_nm\n";
    for (const auto& sample : samples) {
        file << sample.time << ',' << sample.state(0) << ',' << sample.state(1) << ','
             << sample.state(2) << ',' << sample.state(3) << ',' << sample.torque(0) << '\n';
    }
    file.close();
    if (!file) {
        throw std::runtime_error("could not write " + path);
    }
}

Result simulateOne(const std::string& name, const Rig& rig, const Arguments& arguments) {
    DoublePendulumParameters actual = rig.pendulum;
    for (LinkParameters* link : {&actual.upper, &actual.lower}) {
        link->mass *= arguments.mass;
        link->com_inertia *= arguments.mass;
    }
    SimulationOptions<4, 1> options;
    options.duration = arguments.duration;
    options.limits = rig.torque_limits;
    options.delay_periods = 1;

    ControllerOptions tuning;
    tuning.period = options.period;
    tuning.swing_up_file = arguments.plan;
    tuning.policy_file = arguments.policy;
    const auto controller = makeController(name, rig, tuning);
    TimedController timed(*controller);
    EncoderModel encoders;
    encoders.elbow_zero = arguments.elbow_zero * kDegree;
    EncoderFeedback feedback(timed, DoublePendulum(rig.pendulum), options.period, encoders);

    // Hanging is zero, so 180 degrees from upright starts at zero turn of the cable.
    const double upper = (arguments.start - 180.0) * kDegree;
    const Vector<4> start(upper, upper + arguments.bend * kDegree, 0.0, 0.0);
    const auto samples = simulate(DoublePendulum(actual), feedback, start, options);

    constexpr double kUpright = 10.0;  // [deg]
    Result result;
    for (const auto& sample : samples) {
        const Vector<4> error = stateError<4>(sample.state, DoublePendulum::upright().state);
        const double angle = error.head<2>().cwiseAbs().maxCoeff() / kDegree;
        if (angle > kUpright) {
            result.settling = sample.time + options.period;
        }
        if (sample.time > samples.back().time - 1.0) {
            result.sway = std::max(result.sway, angle);
        }
        result.peak_torque = std::max(result.peak_torque, std::abs(sample.torque(0)));
        result.peak_speed = std::max(result.peak_speed, std::abs(sample.state(2)));
        result.furthest_turn = std::max(result.furthest_turn, std::abs(sample.state(0)) / kDegree);
    }
    result.upright = result.settling < samples.back().time - 1.0;
    result.longest = timed.longest();
    if (!arguments.csv.empty()) {
        writeCsv(arguments.csv, samples);
    }
    return result;
}

int run(const Arguments& arguments) {
    const Rig rig = loadRig(arguments.rig);
    const bool all = arguments.controller == "all";
    if (all && !arguments.csv.empty()) {
        throw std::invalid_argument("--csv needs a single controller");
    }

    std::cout << "Start " << arguments.start << " deg from upright, torque limit "
              << rig.torque_limits.max(0) << " N m, encoder noise and one period of delay\n\n"
              << "controller  upright  settling  sway      peak torque  peak speed   turn     "
                 "longest call\n"
              << std::fixed;
    bool every_run_upright = true;
    for (const std::string& name :
         all ? controllerNames() : std::vector<std::string>{arguments.controller}) {
        const Result r = simulateOne(name, rig, arguments);
        every_run_upright = every_run_upright && r.upright;
        std::cout << std::left << std::setw(12) << name << std::setw(9)
                  << (r.upright ? "yes" : "no") << std::right << std::setprecision(2)
                  << std::setw(6) << r.settling << " s" << std::setw(6) << r.sway << " deg"
                  << std::setprecision(3) << std::setw(8) << r.peak_torque << " N m"
                  << std::setprecision(1) << std::setw(8) << r.peak_speed << " rad/s"
                  << std::setprecision(0) << std::setw(5) << r.furthest_turn << " deg"
                  << std::setw(10) << r.longest << " us\n";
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
