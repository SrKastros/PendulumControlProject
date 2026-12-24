/**
 * @file plan_swing_up.cpp
 * @brief Searches for the swing-up of a rig and writes it to a file.
 */
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include "pendulum/rig.hpp"
#include "pendulum/swing_up.hpp"

int main(int argc, char** argv) {
    using namespace pendulum;
    if (argc > 3 || (argc > 1 && std::string(argv[1]) == "--help")) {
        std::cout << "Usage: plan_swing_up [OUTPUT] [RIG_FILE]\n"
                     "Searches for a swing-up and writes OUTPUT (default config/swing_up.json).\n";
        return argc > 3 ? 2 : EXIT_SUCCESS;
    }
    try {
        const auto begin = std::chrono::steady_clock::now();
        const std::string output = argc > 1 ? argv[1] : PENDULUM_SWING_UP_FILE;
        const Rig rig = loadRig(argc > 2 ? argv[2] : PENDULUM_RIG_FILE);
        SwingUpSearch options;
        // The motor stops 30 degrees before the end of the cable. Stay clear of that too.
        options.shoulder_travel = rig.shoulder_travel - 45.0 * kPi / 180.0;
        options.shoulder_speed = 0.65 * rig.velocity_limit;
        const SwingUpPlan plan =
            SwingUpPlan::search(DoublePendulum(rig.pendulum), rig.torque_limits, options);
        plan.save(output);

        Vector<4> most = Vector<4>::Zero();
        double elbow_speed = 0.0;
        for (std::size_t k = 0; k <= plan.size(); ++k) {
            most = most.cwiseMax(plan.state(k).cwiseAbs());
            elbow_speed = std::max(elbow_speed, std::abs(plan.state(k)(3) - plan.state(k)(2)));
        }
        const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - begin;
        std::cout << "Swing-up of " << static_cast<double>(plan.size()) * plan.period() << " s\n"
                  << "Largest shoulder angle " << most(0) * 180.0 / kPi << " deg, speed " << most(2)
                  << " rad/s\nLargest elbow speed " << elbow_speed << " rad/s\n"
                  << "Wrote " << output << " after " << elapsed.count() << " s\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::cerr << "plan_swing_up: " << error.what() << "\n";
        return EXIT_FAILURE;
    }
}
