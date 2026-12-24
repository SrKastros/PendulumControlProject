/**
 * @file pendulum_mujoco.cpp
 * @brief Runs every controller on the MuJoCo model of the 3D design.
 *
 * MuJoCo computes the motion from the masses of the CAD parts, independently of DoublePendulum. The
 * controllers see noisy encoders, must swing both links up and hold them there, and the motion must
 * match the C++ simulation.
 */
#include <mujoco/mujoco.h>

#include <Eigen/LU>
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
#include "pendulum/encoder_feedback.hpp"
#include "pendulum/simulation.hpp"

namespace {

using namespace pendulum;

constexpr double kDegree = kPi / 180.0;
constexpr double kPeriod = 0.002;
constexpr std::size_t kPeriods = 5000;
constexpr std::size_t kLastSecond = 500;
constexpr double kLargestSway = 4.0 * kDegree;
constexpr double kLargestDifference = 5.0 * kDegree;

using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

/// Joint angles at which gravity needs no torque, near hanging. The parts are not symmetric, so
/// these differ from zero by some tenths of a degree. The rig's encoders are zeroed here too.
Vector<2> hangingAngles(const mjModel* model) {
    const Data data(mj_makeData(model), &mj_deleteData);
    const auto gravity = [&](const Vector<2>& angles) {
        data->qpos[0] = angles(0);
        data->qpos[1] = angles(1);
        mj_forward(model, data.get());
        return Vector<2>(data->qfrc_bias[0], data->qfrc_bias[1]);
    };
    constexpr double kStep = 1e-4;
    Vector<2> angles = Vector<2>::Zero();
    for (int i = 0; i < 5; ++i) {
        Matrix<2, 2> slope;
        for (int j = 0; j < 2; ++j) {
            const Vector<2> offset = kStep * Vector<2>::Unit(j);
            slope.col(j) = (gravity(angles + offset) - gravity(angles - offset)) / (2.0 * kStep);
        }
        angles -= slope.inverse() * gravity(angles);
    }
    return angles;
}

int run(const std::string& csv_folder) {
    std::array<char, 1000> error{};
    const Model model(mj_loadXML(PENDULUM_MJCF_FILE, nullptr, error.data(), error.size()),
                      &mj_deleteModel);
    if (!model) {
        throw std::runtime_error(std::string("MuJoCo: ") + error.data());
    }
    const Vector<2> zero = hangingAngles(model.get());
    const auto substeps = static_cast<int>(std::lround(kPeriod / model->opt.timestep));
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const DoublePendulum equations(rig.pendulum);
    ControllerOptions tuning;
    tuning.period = kPeriod;
    tuning.swing_up_file = PENDULUM_SWING_UP_FILE;
    tuning.policy_file = PENDULUM_POLICY_FILE;

    std::cout << "controller  sway in the last second  largest difference to the C++ simulation\n"
              << std::fixed << std::setprecision(2);
    bool passed = true;
    for (const std::string& name : controllerNames()) {
        const auto controller = makeController(name, rig, tuning);
        SimulationOptions<4, 1> options;
        options.period = kPeriod;
        options.duration = static_cast<double>(kPeriods) * kPeriod;
        options.limits = rig.torque_limits;
        // From rest, so that both swing-ups begin in the same cycle. The two models treat dry
        // friction differently, and links that still sway would settle at slightly other times.
        const Vector<4> start = Vector<4>::Zero();
        EncoderFeedback expected_feedback(*controller, equations, kPeriod);
        const auto expected = simulate(equations, expected_feedback, start, options);

        const Data data(mj_makeData(model.get()), &mj_deleteData);
        data->qpos[0] = start(0) + zero(0);
        data->qpos[1] = start(1) - start(0) + zero(1);
        EncoderFeedback feedback(*controller, equations, kPeriod);
        feedback.reset();
        std::ofstream csv;
        if (!csv_folder.empty()) {
            csv.open(csv_folder + "/" + name + ".csv");
            csv << "time_s,shoulder_rad,elbow_rad,upper_rad,lower_rad,torque_nm\n";
        }
        double difference = 0.0;
        double sway = 0.0;
        for (std::size_t k = 0; k < kPeriods; ++k) {
            const double upper = data->qpos[0] - zero(0);
            const double upper_speed = data->qvel[0];
            const Vector<4> state(upper, upper + data->qpos[1] - zero(1), upper_speed,
                                  upper_speed + data->qvel[1]);
            const Vector<2> apart = stateError<4>(state, expected[k].state).head<2>();
            difference = std::max(difference, apart.cwiseAbs().maxCoeff());
            if (k + kLastSecond >= kPeriods) {
                const Vector<4> off = stateError<4>(state, DoublePendulum::upright().state);
                sway = std::max(sway, off.head<2>().cwiseAbs().maxCoeff());
            }
            data->ctrl[0] = feedback.compute(state)(0);
            csv << static_cast<double>(k) * kPeriod << ',' << data->qpos[0] << ',' << data->qpos[1]
                << ',' << state(0) << ',' << state(1) << ',' << data->ctrl[0] << '\n';
            for (int i = 0; i < substeps; ++i) {
                mj_step(model.get(), data.get());
            }
        }
        const bool good = sway < kLargestSway && difference < kLargestDifference;
        passed = passed && good;
        std::cout << std::left << std::setw(12) << name << std::right << std::setw(6)
                  << sway / kDegree << " deg" << std::setw(20) << difference / kDegree << " deg  "
                  << (good ? "pass" : "FAIL") << "\n";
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
