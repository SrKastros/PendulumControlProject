/**
 * @file pendulum_rig.cpp
 * @brief Runs the double pendulum with its safety supervisor and operator screen, simulated or
 * real.
 */
#include <pthread.h>
#include <sys/mman.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "pendulum/controllers.hpp"
#include "pendulum/hw/control_loop.hpp"
#include "pendulum/hw/drive_config.hpp"
#include "pendulum/hw/external_controller.hpp"
#include "pendulum/hw/linux_drivers.hpp"
#include "pendulum/sim/link.hpp"
#include "pendulum/tour.hpp"
#include "rig/backend.hpp"
#include "rig/ros_bridge.hpp"
#include "rig/server.hpp"
#include "rig/telemetry.hpp"

namespace {

using namespace pendulum;
using namespace pendulum::rig;

constexpr hw::Micros kPeriod = kControlPeriod.count();
/// Longest age of a command from another program. The real drive waits 20 ms for its commands too;
/// a simulation may run on a busy computer.
constexpr std::chrono::milliseconds kExternalReal(20);
constexpr std::chrono::milliseconds kExternalSimulated(100);
constexpr const char* kUsage =
    "Usage: pendulum_rig [options]\n"
    "Runs the double pendulum and serves its operator screen on this computer.\n\n"
    "  --backend NAME     Where the commands go (default sim):\n"
    "                       sim     simulation in this program\n"
    "                       mujoco  the same with the physics of MuJoCo, if built with it\n"
    "                       link    a simulator in another process, such as Gazebo\n"
    "                       odrive  the real robot; can move real motors\n"
    "  --link-port N      UDP port of that simulator (default 47360)\n"
    "  --controller NAME  First controller: pid, mpc, neural, cascade or rl (default mpc)\n"
    "  --ros              Also talk ROS 2, and offer the controller external, whose commands\n"
    "                     come from another node; needs the build of docs/ros2.md\n"
    "  --external-mode M  Commands of external: torque, velocity or position (default torque)\n"
    "  --port N           Port of the operator screen (default 8080)\n"
    "  --log FILE         Write every control cycle as CSV\n"
    "  --headless S       Simulate S seconds of the tour without a screen\n"
    "  --monitor          Print both encoder counts and drive states; sends no command\n"
    "  --drive FILE       Wiring and calibration (default config/drive.json)\n"
    "  --rig FILE         Rig parameters (default hardware/generated/plant_parameters.json)\n"
    "  --policy FILE      Neural network weights (default config/policy.json)\n"
    "  --rl-policy FILE   Policy of the rl controller (default config/policy_rl.json)\n"
    "  --help             Show this text\n";

struct Arguments {
    std::string backend = "sim";
    int link_port = sim::kLinkPort;
    bool monitor = false;
    bool help = false;
    bool ros = false;
    ControlMode external_mode = ControlMode::Torque;
    std::string controller = "mpc";
    int port = 8080;
    std::string log;
    std::optional<double> headless;
    std::string drive = PENDULUM_DRIVE_FILE;
    std::string rig = PENDULUM_RIG_FILE;
    std::string policy = PENDULUM_POLICY_FILE;
    std::string rl_policy = PENDULUM_RL_POLICY_FILE;
};

double number(const std::string& name, const std::string& text) {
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

int parsePort(const std::string& name, const std::string& text) {
    const double port = number(name, text);
    if (port < 1 || port > 65535 || port != std::floor(port)) {
        throw std::invalid_argument(name + " must be between 1 and 65535");
    }
    return static_cast<int>(port);
}

ControlMode parseMode(const std::string& text) {
    for (const auto mode : {ControlMode::Torque, ControlMode::Velocity, ControlMode::Position}) {
        if (text == controlModeName(mode)) {
            return mode;
        }
    }
    throw std::invalid_argument("unknown mode: " + text);
}

Arguments parse(const std::vector<std::string>& words) {
    Arguments a;
    for (std::size_t i = 0; i < words.size(); ++i) {
        const std::string& name = words[i];
        if (name == "--help") {
            a.help = true;
            return a;
        }
        if (name == "--monitor") {
            a.monitor = true;
            continue;
        }
        if (name == "--ros") {
            a.ros = true;
            continue;
        }
        if (i + 1 == words.size()) {
            throw std::invalid_argument("unknown option or missing value: " + name);
        }
        const std::string& value = words[++i];
        if (name == "--backend") {
            const auto& known = backendNames();
            if (std::find(known.begin(), known.end(), value) == known.end()) {
                throw std::invalid_argument("unknown backend: " + value);
            }
            a.backend = value;
        } else if (name == "--link-port") {
            a.link_port = parsePort(name, value);
        } else if (name == "--controller") {
            a.controller = value;
        } else if (name == "--external-mode") {
            a.external_mode = parseMode(value);
        } else if (name == "--port") {
            a.port = parsePort(name, value);
        } else if (name == "--log") {
            a.log = value;
        } else if (name == "--headless") {
            a.headless = number(name, value);
        } else if (name == "--drive") {
            a.drive = value;
        } else if (name == "--rig") {
            a.rig = value;
        } else if (name == "--policy") {
            a.policy = value;
        } else if (name == "--rl-policy") {
            a.rl_policy = value;
        } else {
            throw std::invalid_argument("unknown option: " + name);
        }
    }
    const bool real = a.backend == "odrive";
    if (real && a.headless) {
        throw std::invalid_argument("--headless is only for the simulation");
    }
    if (a.ros && (a.headless || a.monitor)) {
        throw std::invalid_argument("--ros works with the operator screen only");
    }
    if (a.monitor && !real) {
        throw std::invalid_argument("--monitor needs --backend odrive");
    }
    return a;
}

std::atomic<bool> quit{false};
static_assert(std::atomic<bool>::is_always_lock_free, "needed in a signal handler");

/// Keeps memory in place and asks for real-time priority; explains what is missing.
void prepareRealtime() {
    if (::mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        std::cerr << "Warning: could not lock memory; the loop may be late.\n";
    }
    sched_param priority{};
    priority.sched_priority = 80;
    if (::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &priority) != 0) {
        std::cerr
            << "Warning: no real-time priority. Allow it with 'ulimit -r 90' or limits.conf.\n";
    }
}

/// Cycles at fixed times until asked to stop, then makes sure that the motors are off.
void runLoop(const std::stop_token& stop, hw::ControlLoop& loop, Backend& backend,
             Telemetry& telemetry, RosBridge* ros) {
    if (backend.real()) {
        prepareRealtime();
    }
    const std::chrono::microseconds period(kPeriod);
    auto next = std::chrono::steady_clock::now();
    while (!stop.stop_requested()) {
        const hw::RobotState state = loop.cycle(backend.now());
        telemetry.publish(state);
        if (ros != nullptr) {
            ros->publish(state);
        }
        backend.afterCycle(kPeriod);
        next += period;
        // After a pause of this computer the simulation carries on instead of catching up.
        if (!backend.real() && std::chrono::steady_clock::now() > next + 50 * period) {
            next = std::chrono::steady_clock::now();
        }
        std::this_thread::sleep_until(next);
    }
    hw::DriveCommand off;
    off.action = hw::DriveAction::Estop;
    for (int i = 0; i < 3; ++i) {
        backend.drive().send(off);
    }
}

/// Arms and follows the tour as fast as possible, then says how well the links followed.
int runHeadless(double seconds, hw::ControlLoop& loop, Backend& backend, Telemetry& telemetry) {
    constexpr long kArm = 50;     // Cycles until the drive has reported everything.
    constexpr long kStart = 100;  // Cycle at which the tour begins, after arming.
    constexpr double kAllowed = 10.0 * kPi / 180.0;
    const double period = static_cast<double>(kPeriod) * 1e-6;
    const long cycles = kStart + std::lround(seconds / period);
    hw::RobotState last;
    double largest = 0.0;
    for (long i = 0; i < cycles; ++i) {
        loop.keepAlive();
        if (i == kArm) {
            loop.requestArm();
        }
        for (const TourStep& step : tour()) {
            if (i == kStart + std::lround(step.time / period)) {
                loop.command({step.link, step.spin, step.value});
            }
        }
        last = loop.cycle(backend.now());
        telemetry.publish(last);
        backend.afterCycle(kPeriod);
        if (last.mode == hw::Mode::Active) {
            largest =
                std::max(largest, (last.position - last.reference.angle).cwiseAbs().maxCoeff());
        }
        if (i % 1000 == 999) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));  // Lets the log catch up.
        }
    }
    const bool good = last.mode == hw::Mode::Active && largest < kAllowed;
    std::cout << "Mode " << hw::modeName(last.mode) << ", faults " << hw::faultNames(last.faults)
              << ", links within " << largest * 180.0 / kPi
              << " deg of the reference: " << (good ? "good" : "not good") << "\n";
    return good ? EXIT_SUCCESS : EXIT_FAILURE;
}

/// Shows what the drive reports for both motors, for finding their zeros and directions.
int runMonitor(const hw::RigConfig& config, double ratio) {
    hw::SocketCanBus bus(config.drive);
    hw::CanDrive drive(bus, config.drive);
    std::cout << "Listening on "
              << config.drive.interface << ". Turn the links by hand; press Ctrl+C to end.\n";
    while (!quit) {
        drive.requestReports();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const hw::DriveFeedback f = drive.feedback();
        std::cout << "\r";
        for (std::size_t i = 0; i < hw::kMotors; ++i) {
            std::cout << "motor " << i + 1 << " count ";
            if (const auto count = drive.count(i)) {
                std::cout << *count;
            } else {
                std::cout << "none";
            }
            std::cout << " link " << f.axes.at(i).motor_angle / ratio * 180.0 / kPi << " deg state "
                      << static_cast<int>(f.axes.at(i).state) << " error 0x" << std::hex
                      << f.axes.at(i).axis_error << std::dec << "  ";
        }
        std::cout << "bus " << f.bus_voltage << " V        " << std::flush;
    }
    std::cout << "\n";
    return EXIT_SUCCESS;
}

/// Builds every controller. On real motors the loops inside the drive have to be allowed first.
std::vector<hw::NamedController> makeControllers(const Arguments& a, const Rig& rig,
                                                 bool torque_only) {
    ControllerOptions options;
    options.period = static_cast<double>(kPeriod) * 1e-6;
    options.policy_file = a.policy;
    options.rl_policy_file = a.rl_policy;
    std::vector<hw::NamedController> result;
    for (const std::string& name : controllerNames()) {
        auto controller = makeController(name, rig, options);
        if (!torque_only || controller->mode() == ControlMode::Torque) {
            result.push_back({name, std::move(controller)});
        }
    }
    return result;
}

int run(const Arguments& a) {
    std::signal(SIGINT, [](int) { quit = true; });
    std::signal(SIGTERM, [](int) { quit = true; });

    const hw::RigConfig config = hw::loadRigConfig(a.drive);
    const Rig rig = hw::limitedRig(loadRig(a.rig), config);
    if (a.monitor) {
        return runMonitor(config, rig.gear_ratio);
    }
    const bool real = a.backend == "odrive";
    if (real && !config.calibrated) {
        throw std::runtime_error("an encoder zero in " + a.drive +
                                 " is not set. Find it with --monitor, as docs/bring-up.md shows");
    }

    hw::SafetyConfig limits = hw::safetyLimits(rig, config);
    limits.period = kPeriod;
    const auto backend =
        makeBackend(a.backend, rig, config, static_cast<std::uint16_t>(a.link_port));
    const bool torque_only = real && !config.drive_loops_allowed;
    std::vector<hw::NamedController> controllers = makeControllers(a, rig, torque_only);
    hw::ExternalController* external = nullptr;
    if (a.ros) {
        if (torque_only && a.external_mode != ControlMode::Torque) {
            throw std::invalid_argument("only torque commands are allowed on the real motors yet");
        }
        auto controller = std::make_unique<hw::ExternalController>(
            a.external_mode, real ? kExternalReal : kExternalSimulated);
        external = controller.get();
        controllers.push_back({"external", std::move(controller)});
    }
    hw::ControlLoop loop(DoublePendulum(rig.pendulum), backend->drive(), backend->estop(), limits,
                         config.motion, std::move(controllers), hw::driveTuning(rig, config));
    if (!loop.selectController(a.controller)) {
        throw std::invalid_argument("controller '" + a.controller + "' does not exist");
    }
    if (!real) {
        loop.confirmHanging();  // The simulated links start hanging.
    }
    Telemetry telemetry(a.log);
    if (a.headless) {
        return runHeadless(*a.headless, loop, *backend, telemetry);
    }

    std::unique_ptr<RosBridge> ros;
    if (external != nullptr) {
        ros = std::make_unique<RosBridge>(loop, *external, real);
    }
    const Server server(loop, *backend, telemetry,
                        {limits, config.motion, rig.pendulum.upper_length, rig.lower_length,
                         PENDULUM_UI_DIR, a.port});
    std::cout << (real ? "REAL MOTORS. Keep the stop button within reach.\n" : "Simulation.\n")
              << "Open http://localhost:" << a.port << " (Ctrl+C ends the program)\n"
              << std::flush;
    const std::jthread control([&](const std::stop_token& stop) {
        try {
            runLoop(stop, loop, *backend, telemetry, ros.get());
        } catch (const std::exception& error) {
            hw::DriveCommand off;
            off.action = hw::DriveAction::Estop;
            backend->drive().send(off);
            std::cerr << "Control loop: " << error.what() << "\n";
            quit = true;
        }
    });
    while (!quit) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (telemetry.dropped() > 0) {
        std::cerr << "Warning: " << telemetry.dropped() << " cycles are missing from the log.\n";
    }
    return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> all(argv + 1, argv + argc);
        const bool ros = std::find(all.begin(), all.end(), "--ros") != all.end();
        const Arguments arguments = parse(ros ? RosBridge::start(argc, argv) : all);
        if (arguments.help) {
            std::cout << kUsage;
            return EXIT_SUCCESS;
        }
        return run(arguments);
    } catch (const std::exception& error) {
        std::cerr << "pendulum_rig: " << error.what() << "\nTry pendulum_rig --help\n";
        return 2;
    }
}
