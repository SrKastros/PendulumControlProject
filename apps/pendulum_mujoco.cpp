/**
 * @file pendulum_mujoco.cpp
 * @brief Runs every controller on the MuJoCo model of the 3D design.
 *
 * MuJoCo computes the motion from the masses of the CAD parts, independently of DoublePendulum. The
 * controllers see noisy encoders, both links must follow the tour, and the motion must match the
 * C++ simulation. Each torque is also tried alone, which finds swapped motors.
 */
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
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
#include "pendulum/simulation.hpp"
#include "pendulum/tour.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr double kLargestError = 5.0 * kDegree;
constexpr double kLargestDifference = 2.0 * kDegree;

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

/// MuJoCo measures the elbow from the upper link; this library uses absolute angles.
Vector<4> stateOf(const mjData& data) {
    return {data.qpos[0], data.qpos[0] + data.qpos[1], data.qvel[0], data.qvel[0] + data.qvel[1]};
}

/// Largest relative difference of the accelerations at several states, without dry friction.
double accelerationDifference(mjModel* model, const DoublePendulumParameters& parameters) {
    DoublePendulumParameters smooth = parameters;
    smooth.upper.coulomb_friction = smooth.lower.coulomb_friction = 0.0;
    const DoublePendulum equations(smooth);
    const double joint_friction = model->dof_frictionloss[0];
    const double tendon_friction = model->tendon_frictionloss[0];
    model->dof_frictionloss[0] = model->tendon_frictionloss[0] = 0.0;
    const Data data(mj_makeData(model), &mj_deleteData);
    double worst = 0.0;
    for (const Vector<4>& state : {Vector<4>(0.4, -1.1, 0.0, 0.0), Vector<4>(2.0, 0.7, 3.0, -4.0),
                                   Vector<4>(-1.3, 2.9, -5.0, 6.0)}) {
        for (const Vector<2>& torque :
             {Vector<2>(0.0, 0.0), Vector<2>(0.2, 0.0), Vector<2>(0.0, 0.2)}) {
            data->qpos[0] = state(0);
            data->qpos[1] = state(1) - state(0);
            data->qvel[0] = state(2);
            data->qvel[1] = state(3) - state(2);
            data->ctrl[0] = torque(0);
            data->ctrl[1] = torque(1);
            mj_forward(model, data.get());
            const Vector<2> found(data->qacc[0], data->qacc[0] + data->qacc[1]);
            const Vector<2> expected = equations.derivative(state, torque).tail<2>();
            worst = std::max(worst, (found - expected).norm() / expected.norm());
        }
    }
    model->dof_frictionloss[0] = joint_friction;
    model->tendon_frictionloss[0] = tendon_friction;
    return worst;
}

int run(const std::string& csv_folder) {
    std::array<char, 1000> error{};
    const Model model(mj_loadXML(PENDULUM_MJCF_FILE, nullptr, error.data(), error.size()),
                      &mj_deleteModel);
    if (!model) {
        throw std::runtime_error(std::string("MuJoCo: ") + error.data());
    }
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const DoublePendulum equations(rig.pendulum);
    ControllerOptions tuning;
    tuning.policy_file = PENDULUM_POLICY_FILE;
    const double period = tuning.period;
    const auto substeps = static_cast<int>(std::lround(period / model->opt.timestep));

    const double apart = accelerationDifference(model.get(), rig.pendulum);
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

        const Data data(mj_makeData(model.get()), &mj_deleteData);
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
            const Vector<4> state = stateOf(*data);
            const Reference& reference = expected[k].reference;
            const auto distance = [&state](const Vector<2>& angles) {
                return (state.head<2>() - angles).cwiseAbs().maxCoeff();
            };
            difference = std::max(difference, distance(expected[k].state.head<2>()));
            largest = std::max(largest, distance(reference.angle));
            const Vector<2> torque = feedback.compute(state, reference);
            data->ctrl[0] = torque(0);
            data->ctrl[1] = torque(1);
            csv << expected[k].time << ',' << data->qpos[0] << ',' << data->qpos[1] << ','
                << state(0) << ',' << state(1) << ',' << torque(0) << ',' << torque(1) << '\n';
            for (int i = 0; i < substeps; ++i) {
                mj_step(model.get(), data.get());
            }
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
