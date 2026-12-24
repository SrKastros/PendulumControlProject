/**
 * @file pendulum_mujoco.cpp
 * @brief Runs every controller on the MuJoCo model of the 3D design.
 *
 * MuJoCo computes the motion from the masses of the CAD parts, independently of SinglePendulum. The
 * controllers must balance it, and the motion must match the C++ simulation.
 */
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/simulation.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr double kPeriod = 0.002;
constexpr int kPeriods = 2500;
// The two models treat dry friction near rest differently, so the paths differ slightly.
constexpr double kLargestDifference = 3.0 * kDegree;
constexpr double kLargestFinalError = 0.5 * kDegree;
// The network has no integral action, so dry friction can hold the link slightly off upright.
constexpr double kLargestErrorWithoutIntegral = 1.5 * kDegree;

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

int run(const std::string& csv_folder) {
    std::array<char, 1000> error{};
    const Model model(mj_loadXML(PENDULUM_MJCF_FILE, nullptr, error.data(), error.size()),
                      &mj_deleteModel);
    if (!model) {
        throw std::runtime_error(std::string("MuJoCo: ") + error.data());
    }
    const auto substeps = static_cast<int>(std::lround(kPeriod / model->opt.timestep));
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const SinglePendulum equations(rig.pendulum);
    ControllerOptions tuning;
    tuning.period = kPeriod;
    tuning.policy_file = PENDULUM_POLICY_FILE;

    std::cout << "controller  start    final error  largest difference to the C++ simulation\n"
              << std::fixed << std::setprecision(3);
    bool passed = true;
    for (const std::string& name : controllerNames()) {
        for (const double start : {0.05, kPi + 20.0 * kDegree}) {
            const auto controller = makeController(name, rig, tuning);
            SimulationOptions<2, 1> options;
            options.period = kPeriod;
            options.duration = kPeriods * kPeriod;
            options.limits = rig.torque_limits;
            const auto expected = simulate(equations, *controller, {start, 0.0}, options);

            const Data data(mj_makeData(model.get()), &mj_deleteData);
            data->qpos[0] = start;
            controller->reset();
            std::ofstream csv;
            if (!csv_folder.empty() && start < 1.0) {
                csv.open(csv_folder + "/" + name + ".csv");
                csv << "time_s,angle_rad,rate_rad_s,torque_nm\n";
            }
            double difference = 0.0;
            for (std::size_t k = 0; k < kPeriods; ++k) {
                difference =
                    std::max(difference, std::abs(wrapAngle(data->qpos[0] - expected[k].state(0))));
                data->ctrl[0] = controller->compute(Vector<2>(data->qpos[0], data->qvel[0]))(0);
                csv << static_cast<double>(k) * kPeriod << ',' << data->qpos[0] << ','
                    << data->qvel[0] << ',' << data->ctrl[0] << '\n';
                for (int i = 0; i < substeps; ++i) {
                    mj_step(model.get(), data.get());
                }
            }
            const double final_error = std::abs(wrapAngle(data->qpos[0] - kPi));
            const double allowed =
                name == "neural" ? kLargestErrorWithoutIntegral : kLargestFinalError;
            const bool good = final_error < allowed && difference < kLargestDifference;
            passed = passed && good;
            std::cout << std::left << std::setw(12) << name << std::setw(9)
                      << (start < 1.0 ? "hanging" : "20 deg") << std::setw(6)
                      << final_error / kDegree << " deg   " << difference / kDegree << " deg  "
                      << (good ? "pass" : "FAIL") << "\n";
        }
    }
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc > 1 ? argv[1] : "");
    } catch (const std::exception& error) {
        std::cerr << "pendulum_mujoco: " << error.what() << "\n"
                  << "Usage: pendulum_mujoco [FOLDER]   writes the motion from hanging as CSV\n";
        return 2;
    }
}
