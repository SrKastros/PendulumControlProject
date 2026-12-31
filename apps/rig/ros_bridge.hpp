/**
 * @file ros_bridge.hpp
 * @brief ROS 2 interface of the program, beside the operator screen.
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "pendulum/hw/control_loop.hpp"
#include "pendulum/hw/external_controller.hpp"

namespace pendulum::rig {

/**
 * @brief Publishes every hw::RobotState and passes requests from ROS 2 to the control loop.
 *
 * | Name | Kind | Type |
 * | --- | --- | --- |
 * | `/pendulum/state` | Published every cycle | `pendulum_msgs/RobotState` |
 * | `/pendulum/joint_command` | Read by the controller `external` | `pendulum_msgs/JointCommand` |
 * | `/pendulum/motion` | Read | `pendulum_msgs/MotionCommand` |
 * | `/pendulum/select_controller` | Service | `pendulum_msgs/SelectController` |
 * | `/pendulum/stop`, `lower` | Service | `std_srvs/Trigger` |
 * | `/pendulum/start`, `clear_fault`, `confirm_hanging` | Service | `std_srvs/Trigger` |
 *
 * ROS 2 messages can come from another computer, whose user does not see the robot. So on real
 * motors the last three are refused: only the operator screen starts them, and it stays open.
 */
class RosBridge {
  public:
    /// True if this program was built with ROS 2.
    static bool available();

    /**
     * @brief Starts ROS 2 with the words after `--ros-args`.
     * @return The other words of the command line.
     */
    static std::vector<std::string> start(int argc, char** argv);

    /**
     * @param loop     Control loop; must outlive this object.
     * @param external Controller that takes the joint commands; must outlive this object.
     * @param real     The motors are real.
     * @throws std::runtime_error if this program was built without ROS 2.
     */
    RosBridge(hw::ControlLoop& loop, hw::ExternalController& external, bool real);
    ~RosBridge();
    RosBridge(const RosBridge&) = delete;
    RosBridge& operator=(const RosBridge&) = delete;

    /// Hands over the state of one cycle. Never waits. Control thread only.
    void publish(const hw::RobotState& state);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace pendulum::rig
