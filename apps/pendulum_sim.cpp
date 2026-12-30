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
#include <stdexcept>
#include <string>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/simulation.hpp"
#include "pendulum/tour.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr const char* kUsage =
    "Usage: pendulum_sim [options]\n"
    "Lets the arm go up, fold, stretch out level, turn without end and come down.\n\n"
    "  --controller NAME  pid, mpc, neural, cascade, rl, or all to compare them (default mpc)\n"
    "  --mass FACTOR      Real mass of both links over the modelled one (default 1)\n"
    "  --friction FACTOR  Real friction over the modelled one (default 1)\n"
    "  --rig FILE         Rig parameters (default hardware/generated/plant_parameters.json)\n"
    "  --policy FILE      Neural network weights (default config/policy.json)\n"
    "  --rl-policy FILE   Policy of the rl controller (default config/policy_rl.json)\n"
    "  --csv FILE         Write the motion; needs a single controller\n"
    "  --help             Show this text\n";

struct Arguments {
    std::string controller = "mpc";
    double mass = 1.0;
    double friction = 1.0;
    std::string rig = PENDULUM_RIG_FILE;
    std::string policy = PENDULUM_POLICY_FILE;
    std::string rl_policy = PENDULUM_RL_POLICY_FILE;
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
        } else if (name == "--mass") {
            result.mass = parseNumber(name, value);
        } else if (name == "--friction") {
            result.friction = parseNumber(name, value);
        } else if (name == "--rig") {
            result.rig = value;
        } else if (name == "--policy") {
            result.policy = value;
        } else if (name == "--rl-policy") {
            result.rl_policy = value;
        } else if (name == "--csv") {
            result.csv = value;
        } else {
            throw std::invalid_argument("unknown option: " + name);
        }
    }
    return result;
}

/// Forwards to another controller and records its longest call.
class TimedController final : public Controller {
  public:
    explicit TimedController(Controller& inner) : inner_(inner) {}

    JointCommand compute(const Vector<4>& state, const Reference& reference) override {
        const auto begin = std::chrono::steady_clock::now();
        const JointCommand command = inner_.compute(state, reference);
        const std::chrono::duration<double, std::micro> elapsed =
            std::chrono::steady_clock::now() - begin;
        longest_ = std::max(longest_, elapsed.count());
        return command;
    }

    ControlMode mode() const override { return inner_.mode(); }
    void reset() override { inner_.reset(); }

    /// Longest call so far [us].
    double longest() const { return longest_; }

  private:
    Controller& inner_;
    double longest_ = 0.0;
};

/// What one simulated run achieved, for the upper and the lower link.
struct Result {
    Vector<2> largest_error = Vector<2>::Zero();  ///< On the way [deg].
    Vector<2> final_error = Vector<2>::Zero();    ///< Largest in the last half second [deg].
    Vector<2> peak_torque = Vector<2>::Zero();    ///< [N m]
    double peak_speed = 0.0;                      ///< [rad/s]
    double longest = 0.0;                         ///< Longest controller call [us].
    bool good = false;                            ///< Both links followed and arrived.
};

void writeCsv(const std::string& path, const std::vector<Sample>& samples) {
    std::ofstream file(path);
    file << "time_s,upper_rad,lower_rad,upper_rad_s,lower_rad_s,upper_reference_rad,"
            "lower_reference_rad,upper_torque_nm,lower_torque_nm\n";
    for (const Sample& s : samples) {
        file << s.time << ',' << s.state(0) << ',' << s.state(1) << ',' << s.state(2) << ','
             << s.state(3) << ',' << s.reference.angle(0) << ',' << s.reference.angle(1) << ','
             << s.torque(0) << ',' << s.torque(1) << '\n';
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
        link->viscous_friction *= arguments.friction;
        link->coulomb_friction *= arguments.friction;
    }
    SimulationOptions options;
    options.duration = kTourLength;
    options.limits = rig.torque_limits;
    options.delay_periods = 1;
    options.script = [&options](double time, ReferenceGenerator& generator) {
        followTour(time, options.period, generator);
    };

    ControllerOptions tuning;
    tuning.period = options.period;
    tuning.policy_file = arguments.policy;
    tuning.rl_policy_file = arguments.rl_policy;
    const auto controller = makeController(name, rig, tuning);
    TimedController timed(*controller);
    EncoderModel encoders;
    encoders.ratio = rig.gear_ratio;
    EncoderFeedback feedback(timed, DoublePendulum(rig.pendulum), options.period, encoders);
    const auto samples = simulate(DoublePendulum(actual), feedback, Vector<4>::Zero(), options);

    Result result;
    for (const Sample& s : samples) {
        const Vector<2> error = (s.state.head<2>() - s.reference.angle).cwiseAbs() / kDegree;
        result.largest_error = result.largest_error.cwiseMax(error);
        if (s.time > samples.back().time - 0.5) {
            result.final_error = result.final_error.cwiseMax(error);
        }
        result.peak_torque = result.peak_torque.cwiseMax(s.torque.cwiseAbs());
        result.peak_speed = std::max(result.peak_speed, s.state.tail<2>().cwiseAbs().maxCoeff());
    }
    result.longest = timed.longest();
    result.good = result.largest_error.maxCoeff() < 15.0 && result.final_error.maxCoeff() < 2.0;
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

    std::cout << "Tour of " << kTourLength << " s, torque limit " << rig.torque_limits.max(0)
              << " N m, encoder noise and one period of delay. Upper / lower link:\n\n"
              << "controller  follows  largest error    error at the end  peak torque        "
                 "peak speed  longest call\n"
              << std::fixed;
    bool every_run_good = true;
    for (const std::string& name :
         all ? controllerNames() : std::vector<std::string>{arguments.controller}) {
        const Result r = simulateOne(name, rig, arguments);
        every_run_good = every_run_good && r.good;
        std::cout << std::left << std::setw(12) << name << std::setw(9) << (r.good ? "yes" : "no")
                  << std::right << std::setprecision(2) << r.largest_error(0) << " / "
                  << r.largest_error(1) << " deg  " << r.final_error(0) << " / " << r.final_error(1)
                  << " deg   " << std::setprecision(3) << r.peak_torque(0) << " / "
                  << r.peak_torque(1) << " N m  " << std::setprecision(1) << r.peak_speed
                  << " rad/s   " << std::setprecision(0) << r.longest << " us\n";
    }
    return every_run_good ? EXIT_SUCCESS : EXIT_FAILURE;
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
