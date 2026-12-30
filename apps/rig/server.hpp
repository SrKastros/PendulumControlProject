/**
 * @file server.hpp
 * @brief Local web server of the operator screen.
 */
#pragma once

#include <memory>
#include <string>

#include "backend.hpp"
#include "pendulum/hw/control_loop.hpp"
#include "telemetry.hpp"

namespace pendulum::rig {

/// Fixed facts that the screen shows.
struct ScreenInfo {
    hw::SafetyConfig limits;    ///< Limits of the supervisor.
    MotionLimits motion;        ///< Limits of planned motions.
    double upper_length = 0.0;  ///< Shoulder to elbow [m].
    double lower_length = 0.0;  ///< Elbow to the end of the lower link [m].
    std::string ui_folder;      ///< Folder with index.html.
    int port = 8080;            ///< TCP port on 127.0.0.1.
};

/**
 * @brief Serves the operator screen and passes its requests to the control loop.
 *
 * It listens on this computer only. Requests that change something need a header that a page from
 * another web site cannot send, so a browser tab cannot start the motors behind the operator's
 * back.
 */
class Server {
  public:
    /// Starts to serve. @throws std::runtime_error if the port is taken or the screen is missing.
    Server(hw::ControlLoop& loop, Backend& backend, Telemetry& telemetry, const ScreenInfo& info);
    ~Server();
    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pendulum::rig
