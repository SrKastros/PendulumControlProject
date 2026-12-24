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
#include "rig/backend.hpp"
#include "rig/server.hpp"
#include "rig/telemetry.hpp"

namespace {

using namespace pendulum;
using namespace pendulum::rig;

constexpr hw::Micros kPeriod = 2000;
constexpr const char* kUsage =
    "Usage: pendulum_rig [options]\n"
    "Runs the double pendulum and serves its operator screen on this computer.\n\n"
    "  --backend NAME     sim or odrive (default sim; odrive can move a real motor)\n"
    "  --controller NAME  First controller: pid, mpc or neural (default mpc)\n"
    "  --window NAME      balance or full (default: full in sim, balance on odrive)\n"
    "  --port N           Port of the operator screen (default 8080)\n"
    "  --log FILE         Write every control cycle as CSV\n"
    "  --headless S       Simulate S seconds without a screen, then print the result\n"
    "  --monitor          Print the encoder count and drive state; sends no command\n"
    "  --drive FILE       Wiring and calibration (default config/drive.json)\n"
    "  --rig FILE         Rig parameters (default hardware/generated/plant_parameters.json)\n"
    "  --plan FILE        Swing-up plan (default config/swing_up.json)\n"
    "  --policy FILE      Neural network weights (default config/policy.json)\n"
    "  --help             Show this text\n";

struct Arguments {
    bool real = false;
    bool monitor = false;
    bool help = false;
    std::string controller = "mpc";
    std::optional<hw::Window> window;
    int port = 8080;
    std::string log;
    std::optional<double> headless;
    std::string drive = PENDULUM_DRIVE_FILE;
    std::string rig = PENDULUM_RIG_FILE;
    std::string plan = PENDULUM_SWING_UP_FILE;
    std::string policy = PENDULUM_POLICY_FILE;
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

template <typename T>
T choice(const std::string& name, const std::string& text,
         const std::vector<std::pair<std::string, T>>& options) {
    for (const auto& [word, value] : options) {
        if (word == text) {
            return value;
        }
    }
    throw std::invalid_argument("unknown value for " + name + ": " + text);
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
        if (i + 1 == words.size()) {
            throw std::invalid_argument("unknown option or missing value: " + name);
        }
        const std::string& value = words[++i];
        if (name == "--backend") {
            a.real = choice<bool>(name, value, {{"sim", false}, {"odrive", true}});
        } else if (name == "--controller") {
            a.controller = value;
        } else if (name == "--window") {
            a.window = choice<hw::Window>(
                name, value, {{"balance", hw::Window::Balance}, {"full", hw::Window::Full}});
        } else if (name == "--port") {
            const double port = number(name, value);
            if (port < 1 || port > 65535 || port != std::floor(port)) {
                throw std::invalid_argument("--port must be between 1 and 65535");
            }
            a.port = static_cast<int>(port);
        } else if (name == "--log") {
            a.log = value;
        } else if (name == "--headless") {
            a.headless = number(name, value);
        } else if (name == "--drive") {
            a.drive = value;
        } else if (name == "--rig") {
            a.rig = value;
        } else if (name == "--plan") {
            a.plan = value;
        } else if (name == "--policy") {
            a.policy = value;
        } else {
            throw std::invalid_argument("unknown option: " + name);
        }
    }
    if (a.real && a.headless) {
        throw std::invalid_argument("--headless is only for the simulation");
    }
    if (a.monitor && !a.real) {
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

/// Cycles at fixed times until asked to stop, then makes sure that the motor is off.
void runLoop(const std::stop_token& stop, hw::ControlLoop& loop, Backend& backend,
             Telemetry& telemetry) {
    if (backend.real()) {
        prepareRealtime();
    }
    const std::chrono::microseconds period(kPeriod);
    auto next = std::chrono::steady_clock::now();
    while (!stop.stop_requested()) {
        telemetry.publish(loop.cycle(backend.now()));
        backend.afterCycle(kPeriod);
        next += period;
        // After a pause of this computer the simulation carries on instead of catching up.
        if (!backend.real() && std::chrono::steady_clock::now() > next + 50 * period) {
            next = std::chrono::steady_clock::now();
        }
        std::this_thread::sleep_until(next);
    }
    for (int i = 0; i < 3; ++i) {
        backend.drive().send(hw::DriveAction::Estop, 0.0);
    }
}

/// Goes through a whole run as fast as possible: rest check, lift if the window needs it, arm.
int runHeadless(double seconds, hw::Window window, hw::ControlLoop& loop, Backend& backend,
                Telemetry& telemetry) {
    constexpr long kLift = 600;  // Cycles; the rest check takes 500.
    const long arm = window == hw::Window::Balance ? kLift + 600 : kLift;
    const long cycles = arm + static_cast<long>(seconds * 1e6 / static_cast<double>(kPeriod));
    hw::CycleReport last;
    for (long i = 0; i < cycles; ++i) {
        loop.keepAlive();
        if (i == kLift && window == hw::Window::Balance) {
            backend.act("lift");
        }
        if (i == arm) {
            loop.requestArm();
        }
        last = loop.cycle(backend.now());
        telemetry.publish(last);
        backend.afterCycle(kPeriod);
        if (i % 1000 == 999) {
            std::this_thread::sleep_for(std::chrono::milliseconds(25));  // Lets the log catch up.
        }
    }
    const double error = std::max(std::abs(wrapAngle(last.state[0] - kPi)),
                                  std::abs(wrapAngle(last.state[1] - kPi))) *
                         180.0 / kPi;
    const bool upright = last.mode == hw::Mode::Active && error < 5.0;
    std::cout << "Mode " << hw::modeName(last.mode) << ", faults " << hw::faultNames(last.faults)
              << ", links within " << error
              << " deg of upright: " << (upright ? "balanced" : "not balanced") << "\n";
    return upright ? EXIT_SUCCESS : EXIT_FAILURE;
}

/// Shows what the drive and both encoders report, for finding their zeros and directions.
int runMonitor(const hw::RigConfig& config) {
    hw::CanDrive drive(config.drive);
    hw::SpiElbowEncoder elbow(config.elbow_encoder.device, config.elbow_encoder.mounting);
    std::cout << "Listening on "
              << config.drive.interface << ". Turn the links by hand; press Ctrl+C to end.\n";
    while (!quit) {
        drive.requestReports();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const hw::DriveFeedback f = drive.feedback();
        std::cout << "\rshoulder count ";
        if (const auto count = drive.count()) {
            std::cout << *count;
        } else {
            std::cout << "none";
        }
        std::cout << "  angle " << f.motor_angle * 180.0 / kPi << " deg  elbow count ";
        const hw::ElbowSample e = elbow.read();
        if (const auto count = elbow.count()) {
            std::cout << *count << "  angle " << e.angle * 180.0 / kPi << " deg"
                      << (e.magnet_ok ? "" : " (check the magnet)");
        } else {
            std::cout << "none";
        }
        std::cout << "  bus " << f.bus_voltage << " V  state " << static_cast<int>(f.state)
                  << "  error 0x" << std::hex << f.axis_error << std::dec << "        "
                  << std::flush;
    }
    std::cout << "\n";
    return EXIT_SUCCESS;
}

std::vector<hw::NamedController> makeControllers(const Arguments& a, const Rig& rig,
                                                 hw::Window window) {
    ControllerOptions options;
    options.period = static_cast<double>(kPeriod) * 1e-6;
    options.policy_file = a.policy;
    // Swinging up leaves the balance window, so there the controllers only balance.
    if (window == hw::Window::Full) {
        options.swing_up_file = a.plan;
    }
    std::vector<hw::NamedController> result;
    for (const std::string& name : controllerNames()) {
        result.push_back({name, makeController(name, rig, options)});
    }
    return result;
}

int run(const Arguments& a) {
    std::signal(SIGINT, [](int) { quit = true; });
    std::signal(SIGTERM, [](int) { quit = true; });

    const Rig rig = loadRig(a.rig);
    const hw::RigConfig config = hw::loadRigConfig(a.drive);
    if (a.monitor) {
        return runMonitor(config);
    }
    if (a.real && !config.calibrated) {
        throw std::runtime_error("an encoder zero in " + a.drive +
                                 " is not set. Find it with --monitor, as docs/bring-up.md shows");
    }

    const hw::Window window = a.window.value_or(a.real ? hw::Window::Balance : hw::Window::Full);
    const hw::SafetyConfig limits = hw::safetyLimits(rig, config, window);
    const auto backend = a.real ? makeHardware(config) : makeSimulation(rig, config);
    hw::ControlLoop loop(DoublePendulum(rig.pendulum), backend->drive(), backend->elbowEncoder(),
                         backend->estop(), limits, makeControllers(a, rig, window));
    if (!loop.selectController(a.controller)) {
        throw std::invalid_argument("controller '" + a.controller + "' does not exist");
    }
    if (!a.real) {
        loop.confirmCable();  // The simulated links start hanging, with a straight cable.
    }
    Telemetry telemetry(a.log);
    if (a.headless) {
        return runHeadless(*a.headless, window, loop, *backend, telemetry);
    }

    const Server server(
        loop, *backend, telemetry,
        {limits, rig.pendulum.upper_length, rig.lower_length, PENDULUM_UI_DIR, a.port});
    std::cout << (a.real ? "REAL MOTOR. Keep the stop button within reach.\n" : "Simulation.\n")
              << "Open http://localhost:" << a.port << " (Ctrl+C ends the program)\n"
              << std::flush;
    const std::jthread control([&](const std::stop_token& stop) {
        try {
            runLoop(stop, loop, *backend, telemetry);
        } catch (const std::exception& error) {
            backend->drive().send(hw::DriveAction::Estop, 0.0);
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
        const Arguments arguments = parse({argv + 1, argv + argc});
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
