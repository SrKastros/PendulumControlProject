/**
 * @file c_api.cpp
 * @brief C interface of LinkServer, for simulators that run in Python.
 *
 * Each function returns a negative number on failure; pendulum_error() then says why. The functions
 * belong to one thread.
 */
#include <exception>
#include <memory>
#include <string>

#include "pendulum/hw/drive_config.hpp"
#include "pendulum/sim/link.hpp"

#define PENDULUM_API extern "C" __attribute__((visibility("default")))

namespace {

using namespace pendulum;

thread_local std::string error;

template <typename Function>
int guarded(Function function) noexcept {
    try {
        return function();
    } catch (const std::exception& failure) {
        error = failure.what();
        return -1;
    }
}

}  // namespace

/// Reason of the last failure.
PENDULUM_API const char* pendulum_error() { return error.c_str(); }

/// Opens the server with the rig and drive files; null on failure.
PENDULUM_API sim::LinkServer* pendulum_server_open(const char* rig_file, const char* drive_file,
                                                   int port) {
    sim::LinkServer* result = nullptr;
    guarded([&] {
        const hw::RigConfig config = hw::loadRigConfig(drive_file);
        sim::OdriveConfig drive;
        drive.can = config.drive;
        drive.tuning = hw::driveTuning(loadRig(rig_file), config);
        result =
            std::make_unique<sim::LinkServer>(drive, static_cast<std::uint16_t>(port)).release();
        return 0;
    });
    return result;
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
