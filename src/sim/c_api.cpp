/**
 * @file c_api.cpp
 * @brief C interface for simulators that run in Python: the server, the controllers and the drive.
 *
 * Functions that open something return null on failure and the others a negative number;
 * pendulum_error() then says why. The functions belong to one thread.
 */
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>

#include "pendulum/controllers.hpp"
#include "pendulum/drive_law.hpp"
#include "pendulum/hw/drive_config.hpp"
#include "pendulum/sim/link.hpp"
#include "pendulum/state_observer.hpp"

#define PENDULUM_API extern "C" __attribute__((visibility("default")))

namespace {

using namespace pendulum;

thread_local std::string error;

/// Read a single fixed-width SI vector, before mutating any controller memory.
template <int N>
Vector<N> input(const double* data) {
    const Eigen::Map<const Vector<N>> value(data);
    if (!value.allFinite()) {
        throw std::invalid_argument("all input values must be finite");
    }
    return value;
}

template <typename Function>
int guarded(Function function) noexcept {
    try {
        return function();
    } catch (const std::exception& failure) {
        error = failure.what();
        return -1;
    }
}

/// Creates something, or returns null and keeps the reason.
template <typename Function>
auto opened(Function function) noexcept -> decltype(function().release()) {
    try {
        return function().release();
    } catch (const std::exception& failure) {
        error = failure.what();
        return nullptr;
    }
}

}  // namespace

/// Reason of the last failure.
PENDULUM_API const char* pendulum_error() { return error.c_str(); }

/// Default hold time for one command, in microseconds.
PENDULUM_API long pendulum_period_us() { return kControlPeriod.count(); }

/// Detect incompatible bindings before computing a command.
PENDULUM_API const char* pendulum_mode_name(int mode) {
    return validControlMode(mode) ? controlModeName(static_cast<ControlMode>(mode)) : "unknown";
}

/// Opens the server with the rig and drive files; null on failure.
PENDULUM_API sim::LinkServer* pendulum_server_open(const char* rig_file, const char* drive_file,
                                                   int port) {
    return opened([&] {
        if (port < 0 || port > 65535) {
            throw std::invalid_argument("invalid UDP port");
        }
        const hw::RigConfig config = hw::loadRigConfig(drive_file);
        sim::OdriveConfig drive;
        drive.can = config.drive;
        drive.tuning = hw::driveTuning(loadRig(rig_file), config);
        return std::make_unique<sim::LinkServer>(drive, static_cast<std::uint16_t>(port));
    });
}

/// Closes a server.
PENDULUM_API void pendulum_server_close(sim::LinkServer* server) {
    const std::unique_ptr<sim::LinkServer> owner(server);
}

/// 1 while no simulated time is owed to the program.
PENDULUM_API int pendulum_server_waiting(const sim::LinkServer* server) {
    return server->waiting() ? 1 : 0;
}

/// Waits up to a time [us] for a request. 0: none, 1: go on, 2: place both links hanging first.
PENDULUM_API int pendulum_server_poll(sim::LinkServer* server, long timeout) {
    return guarded([&] { return !server->poll(timeout) ? 0 : server->takeRestart() ? 2 : 1; });
}

/// Runs the drive for one physics step [us]. Writes the torque at both links [N m].
PENDULUM_API int pendulum_server_tick(sim::LinkServer* server, const double* state, long step,
                                      double* torque) {
    return guarded([&] {
        const Vector<2> result = server->tick(Eigen::Map<const Vector<4>>(state), step);
        Eigen::Map<Vector<2>>(torque, 2) = result;
        return 0;
    });
}

/// Ends one physics step with the new state.
PENDULUM_API int pendulum_server_finish(sim::LinkServer* server, const double* state) {
    return guarded([&] {
        server->finish(Eigen::Map<const Vector<4>>(state));
        return 0;
    });
}

/// Creates a controller of controllerNames(); null on failure.
PENDULUM_API Controller* pendulum_controller_open(const char* name, const char* rig_file,
                                                  const char* policy_file,
                                                  const char* rl_policy_file) {
    return opened([&] {
        ControllerOptions options;
        options.policy_file = policy_file;
        options.rl_policy_file = rl_policy_file;
        return makeController(name, loadRig(rig_file), options);
    });
}

/// Deletes a controller.
PENDULUM_API void pendulum_controller_close(Controller* controller) {
    const std::unique_ptr<Controller> owner(controller);
}

/// Clears the memory of a controller.
PENDULUM_API int pendulum_controller_reset(Controller* controller) {
    return guarded([&] {
        controller->reset();
        return 0;
    });
}

/**
 * @brief Computes the command for one period.
 * @param controller Controller.
 * @param state      Absolute angles [rad] and speeds [rad/s], 4 numbers.
 * @param reference  Wanted angles, speeds and accelerations, 6 numbers.
 * @param command    Receives angles [rad], speeds [rad/s] and torques [N m], 6 numbers.
 * @return The number of the ControlMode.
 */
PENDULUM_API int pendulum_controller_compute(Controller* controller, const double* state,
                                             const double* reference, double* command) {
    return guarded([&] {
        const auto target = input<6>(reference);
        Reference wanted;
        wanted.angle = target.head<2>();
        wanted.rate = target.segment<2>(2);
        wanted.acceleration = target.tail<2>();
        const JointCommand result = controller->compute(input<4>(state), wanted);
        if (!result.allFinite() || result.mode != controller->mode()) {
            throw std::runtime_error("controller returned an invalid command");
        }
        Eigen::Map<Vector<6>>(command, 6) = result.values();
        return static_cast<int>(result.mode);
    });
}

/// Creates the state observer for a rig file; null on failure.
PENDULUM_API StateObserver* pendulum_observer_open(const char* rig_file) {
    return opened([&] {
        return std::make_unique<StateObserver>(DoublePendulum(loadRig(rig_file).pendulum),
                                               ControllerOptions{}.period);
    });
}

/// Deletes an observer.
PENDULUM_API void pendulum_observer_close(StateObserver* observer) {
    const std::unique_ptr<StateObserver> owner(observer);
}

/// Starts an observer again at two measured angles [rad].
PENDULUM_API int pendulum_observer_reset(StateObserver* observer, const double* angles) {
    return guarded([&] {
        observer->reset(input<2>(angles));
        return 0;
    });
}

/// Takes in two angles [rad] and the torques since the last call [N m]; writes the 4 states.
PENDULUM_API int pendulum_observer_update(StateObserver* observer, const double* angles,
                                          const double* torque, double* state) {
    return guarded([&] {
        Eigen::Map<Vector<4>>(state, 4) = observer->update(input<2>(angles), input<2>(torque));
        return 0;
    });
}

/// Creates the control law of both drives; null on failure.
PENDULUM_API DriveStage* pendulum_drive_open(const char* rig_file, const char* drive_file) {
    return opened([&] {
        return std::make_unique<DriveStage>(
            hw::driveTuning(loadRig(rig_file), hw::loadRigConfig(drive_file)));
    });
}

/// Deletes a drive.
PENDULUM_API void pendulum_drive_close(DriveStage* drive) {
    const std::unique_ptr<DriveStage> owner(drive);
}

/**
 * @brief Runs the control law of the drives for one step.
 * @param drive   Drive.
 * @param mode    Number of the ControlMode.
 * @param command Angles, speeds and torques as from pendulum_controller_compute().
 * @param state   Absolute angles [rad] and speeds [rad/s], 4 numbers.
 * @param step    Length of the step [s].
 * @param torque  Receives the torque at both links [N m].
 */
PENDULUM_API int pendulum_drive_torque(DriveStage* drive, int mode, const double* command,
                                       const double* state, double step, double* torque) {
    return guarded([&] {
        if (!validControlMode(mode)) {
            throw std::invalid_argument("unknown control mode");
        }
        const auto held = JointCommand::fromValues(static_cast<ControlMode>(mode),
                                                   Eigen::Map<const Vector<6>>(command));
        Eigen::Map<Vector<2>>(torque, 2) =
            drive->torque(held, Eigen::Map<const Vector<4>>(state), step);
        return 0;
    });
}
