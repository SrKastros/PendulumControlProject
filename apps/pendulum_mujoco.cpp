/**
 * @file pendulum_mujoco.cpp
 * @brief Runs every controller on the MuJoCo model of the 3D design.
 *
 * MuJoCo computes the motion from the masses of the CAD parts, independently of DoublePendulum. The
 * controllers see noisy encoders, both links must follow the tour, and the motion must match the
 * C++ simulation. Each torque is also tried alone, which finds swapped motors.
 */
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/sim/mujoco_plant.hpp"
#include "pendulum/simulation.hpp"
#include "pendulum/tour.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr int kSubsteps = 8;
constexpr double kLargestError = 5.0 * kDegree;
constexpr double kLargestDifference = 2.0 * kDegree;

/// Largest relative difference of the accelerations at several states, without dry friction.
double accelerationDifference(sim::MujocoPlant& plant, const DoublePendulumParameters& parameters) {
    DoublePendulumParameters smooth = parameters;
    smooth.upper.coulomb_friction = smooth.lower.coulomb_friction = 0.0;
    const DoublePendulum equations(smooth);
    double worst = 0.0;
    for (const Vector<4>& state : {Vector<4>(0.4, -1.1, 0.0, 0.0), Vector<4>(2.0, 0.7, 3.0, -4.0),
                                   Vector<4>(-1.3, 2.9, -5.0, 6.0)}) {
        for (const Vector<2>& torque :
             {Vector<2>(0.0, 0.0), Vector<2>(0.2, 0.0), Vector<2>(0.0, 0.2)}) {
            const Vector<2> found = plant.acceleration(state, torque, false);
            const Vector<2> expected = equations.derivative(state, torque).tail<2>();
            worst = std::max(worst, (found - expected).norm() / expected.norm());
        }
    }
    return worst;
}

int run(const std::string& csv_folder) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const DoublePendulum equations(rig.pendulum);
    ControllerOptions tuning;
    tuning.policy_file = PENDULUM_POLICY_FILE;
    tuning.rl_policy_file = PENDULUM_RL_POLICY_FILE;
    const double period = tuning.period;
    const double step = period / kSubsteps;

    sim::MujocoPlant plant(PENDULUM_MJCF_FILE);
    const double apart = accelerationDifference(plant, rig.pendulum);
    bool passed = apart < 0.01;
    std::cout << std::fixed << std::setprecision(2)
              << "Accelerations differ from the equations by at most " << 100.0 * apart << " %  "
              << (passed ? "pass" : "FAIL")
              << "\n\ncontroller  largest error  largest difference to the C++ simulation\n";
    for (const std::string& name : controllerNames()) {
        const auto controller = makeController(name, rig, tuning);
        SimulationOptions options;
        options.duration = kTourLength;
        options.limits = rig.torque_limits;
        options.script = [period](double time, ReferenceGenerator& generator) {
            followTour(time, period, generator);
        };
        EncoderFeedback expected_feedback(*controller, equations, period);
        const auto expected = simulate(equations, expected_feedback, Vector<4>::Zero(), options);

        plant.setState(Vector<4>::Zero());
        DriveStage stage(options.drive);
        EncoderFeedback feedback(*controller, equations, period);
        feedback.reset();
        std::ofstream csv;
        if (!csv_folder.empty()) {
            std::filesystem::create_directories(csv_folder);
            csv.open(std::filesystem::path(csv_folder) / (name + ".csv"));
            if (!csv) {
                throw std::runtime_error("Cannot write to " + csv_folder);
            }
            csv << "time_s,shoulder_rad,elbow_rad,upper_rad,lower_rad,upper_nm,lower_nm\n";
        }
        double difference = 0.0;
        double largest = 0.0;
        for (std::size_t k = 0; k + 1 < expected.size(); ++k) {
            const Vector<4> state = plant.state();
            const Reference& reference = expected[k].reference;
            const auto distance = [&state](const Vector<2>& angles) {
                return (state.head<2>() - angles).cwiseAbs().maxCoeff();
            };
            difference = std::max(difference, distance(expected[k].state.head<2>()));
            largest = std::max(largest, distance(reference.angle));
            const JointCommand command = feedback.compute(state, reference);
            Vector<2> torque = Vector<2>::Zero();
            for (int i = 0; i < kSubsteps; ++i) {
                torque = options.limits.clamp(stage.torque(command, plant.state(), step));
                plant.step(torque, step);
            }
            csv << expected[k].time << ',' << state(0) << ',' << state(1) - state(0) << ','
                << state(0) << ',' << state(1) << ',' << torque(0) << ',' << torque(1) << '\n';
        }
        const bool good = largest < kLargestError && difference < kLargestDifference;
        passed = passed && good;
        std::cout << std::left << std::setw(12) << name << std::right << std::setw(9)
                  << largest / kDegree << " deg" << std::setw(20) << difference / kDegree
                  << " deg  " << (good ? "pass" : "FAIL") << "\n";
    }
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc > 1 ? argv[1] : "");
    } catch (const std::exception& error) {
        std::cerr << "pendulum_mujoco: " << error.what() << "\n"
                  << "Usage: pendulum_mujoco [FOLDER]   writes the motion as CSV\n";
        return 2;
    }
}
