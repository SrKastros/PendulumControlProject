#include "ros_bridge.hpp"

#ifdef PENDULUM_ROS

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <pendulum_msgs/msg/joint_command.hpp>
#include <pendulum_msgs/msg/motion_command.hpp>
#include <pendulum_msgs/msg/robot_state.hpp>
#include <pendulum_msgs/srv/select_controller.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>

#include "pendulum/hw/ring_buffer.hpp"

namespace pendulum::rig {
namespace {

using CommandMessage = pendulum_msgs::msg::JointCommand;
using MotionMessage = pendulum_msgs::msg::MotionCommand;
using StateMessage = pendulum_msgs::msg::RobotState;
using SelectController = pendulum_msgs::srv::SelectController;
using std_srvs::srv::Trigger;

static_assert(CommandMessage::TORQUE == static_cast<int>(ControlMode::Torque) &&
              CommandMessage::VELOCITY == static_cast<int>(ControlMode::Velocity) &&
              CommandMessage::POSITION == static_cast<int>(ControlMode::Position));
static_assert(StateMessage::DISARMED == static_cast<int>(hw::Mode::Disarmed) &&
              StateMessage::ARMING == static_cast<int>(hw::Mode::Arming) &&
              StateMessage::ACTIVE == static_cast<int>(hw::Mode::Active) &&
              StateMessage::FAULT == static_cast<int>(hw::Mode::Fault) &&
              StateMessage::RECOVERING == static_cast<int>(hw::Mode::Recovering));

std::array<double, 2> pair(const Vector<2>& value) { return {value(0), value(1)}; }

CommandMessage toMessage(const JointCommand& command) {
    CommandMessage message;
    message.mode = static_cast<std::uint8_t>(command.mode);
    message.position = pair(command.position);
    message.velocity = pair(command.velocity);
    message.torque = pair(command.torque);
    return message;
}

JointCommand fromMessage(const CommandMessage& message) {
    // The supervisor stops the motors if the mode is not the one of this run, valid or not.
    return JointCommand::fromValues(static_cast<ControlMode>(message.mode),
                                    {message.position[0], message.position[1], message.velocity[0],
                                     message.velocity[1], message.torque[0], message.torque[1]});
}

}  // namespace

struct RosBridge::Impl {
    hw::ControlLoop& loop;
    hw::ExternalController& external;
    bool real;
    std::vector<std::string> names;
    hw::RingBuffer<hw::RobotState, 64> queue;
    std::atomic<std::uint32_t> arrivals{0};
    std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("pendulum");
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<StateMessage>::SharedPtr states;
    std::vector<std::shared_ptr<void>> kept;  ///< Subscriptions, services and the timer.
    rmw_gid_t sender{};                       ///< Node whose joint commands count.
    std::chrono::steady_clock::time_point last_command;
    std::jthread sending;
    std::jthread receiving;

    Impl(hw::ControlLoop& l, hw::ExternalController& e, bool r)
        : loop(l), external(e), real(r), names(l.names()) {
        states = node->create_publisher<StateMessage>("~/state", rclcpp::QoS(10));
        // Deeper than one, or the messages of a second sender would push out those of the first.
        kept.push_back(node->create_subscription<CommandMessage>(
            "~/joint_command", rclcpp::QoS(10).best_effort(),
            [this](const CommandMessage& message, const rclcpp::MessageInfo& info) {
                receive(message, info.get_rmw_message_info().publisher_gid);
            }));
        kept.push_back(node->create_subscription<MotionMessage>(
            "~/motion", rclcpp::QoS(10), [this](const MotionMessage& message) {
                if (!loop.command({message.link, message.spin, message.value})) {
                    RCLCPP_WARN(node->get_logger(), "This motion command is not valid");
                }
            }));
        kept.push_back(node->create_service<SelectController>(
            "~/select_controller", [this](const SelectController::Request::SharedPtr& request,
                                          const SelectController::Response::SharedPtr& response) {
                response->success = loop.selectController(request->name);
                response->message = response->success ? "" : "no such controller";
            }));
        offer("stop", &hw::ControlLoop::requestStop, true);
        offer("lower", &hw::ControlLoop::requestLower, true);
        offer("start", &hw::ControlLoop::requestArm, !real);
        offer("clear_fault", &hw::ControlLoop::requestReset, !real);
        offer("confirm_hanging", &hw::ControlLoop::confirmHanging, !real);
        if (!real) {
            kept.push_back(node->create_wall_timer(std::chrono::milliseconds(300),
                                                   [this] { loop.keepAlive(); }));
        }
        executor.add_node(node);
        sending = std::jthread([this](const std::stop_token& stop) { send(stop); });
        receiving = std::jthread([this] { executor.spin(); });
    }

    ~Impl() {
        sending.request_stop();
        arrivals.fetch_add(1);
        arrivals.notify_one();
        executor.cancel();
        sending.join();
        receiving.join();
    }

    void offer(const std::string& name, void (hw::ControlLoop::*request)(), bool allowed) {
        kept.push_back(node->create_service<Trigger>(
            "~/" + name, [this, request, allowed](const Trigger::Request::SharedPtr& /*request*/,
                                                  const Trigger::Response::SharedPtr& response) {
                response->success = allowed;
                if (allowed) {
                    (loop.*request)();
                } else {
                    response->message = "on the real robot only the operator screen does this";
                }
            }));
    }

    void receive(const CommandMessage& message, const rmw_gid_t& from) {
        constexpr std::chrono::milliseconds kLeft(500);
        const auto now = std::chrono::steady_clock::now();
        const bool same = std::equal(std::begin(from.data), std::end(from.data), sender.data);
        if (!same && now - last_command < kLeft) {
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                                 "Two nodes send joint commands. The second one is ignored");
            return;
        }
        sender = from;
        last_command = now;
        external.receive(fromMessage(message));
    }

    void send(const std::stop_token& stop) {
        while (!stop.stop_requested()) {
            const std::uint32_t seen = arrivals.load();
            while (const auto state = queue.pop()) {
                states->publish(toMessage(*state));
            }
            arrivals.wait(seen);
        }
    }

    StateMessage toMessage(const hw::RobotState& state) const {
        StateMessage message;
        message.header.stamp = node->now();
        message.time = 1e-6 * static_cast<double>(state.time);
        message.position = pair(state.position);
        message.velocity = pair(state.velocity);
        message.torque = pair(state.torque);
        message.reference_position = pair(state.reference.angle);
        message.reference_velocity = pair(state.reference.rate);
        message.reference_acceleration = pair(state.reference.acceleration);
        message.requested = rig::toMessage(state.requested);
        message.command = rig::toMessage(state.command);
        message.bus_voltage = state.bus_voltage;
        message.compute_time = state.compute_time;
        message.mode = static_cast<std::uint8_t>(state.mode);
        message.faults = state.faults;
        message.fault_names = state.faults == hw::kNone ? "" : hw::faultNames(state.faults);
        message.controller = names.at(state.controller);
        message.homed = state.homed;
        message.lowering = state.lowering;
        return message;
    }
};

bool RosBridge::available() { return true; }

std::vector<std::string> RosBridge::start(int argc, char** argv) {
    // The program handles signals itself, because it has to stop the motors first.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::vector<std::string> words = rclcpp::remove_ros_arguments(argc, argv);
    words.erase(words.begin());
    return words;
}

RosBridge::RosBridge(hw::ControlLoop& loop, hw::ExternalController& external, bool real)
    : impl_(std::make_unique<Impl>(loop, external, real)) {}

RosBridge::~RosBridge() {
    impl_.reset();
    rclcpp::shutdown();
}

void RosBridge::publish(const hw::RobotState& state) {
    impl_->queue.push(state);
    impl_->arrivals.fetch_add(1);
    impl_->arrivals.notify_one();
}

}  // namespace pendulum::rig

#else

#include <stdexcept>

namespace pendulum::rig {

struct RosBridge::Impl {};

bool RosBridge::available() { return false; }

std::vector<std::string> RosBridge::start(int argc, char** argv) { return {argv + 1, argv + argc}; }

RosBridge::RosBridge(hw::ControlLoop& /*loop*/, hw::ExternalController& /*external*/,
                     bool /*real*/) {
    throw std::runtime_error("this program was built without ROS 2, see docs/ros2.md");
}

RosBridge::~RosBridge() = default;

void RosBridge::publish(const hw::RobotState& /*state*/) {}

}  // namespace pendulum::rig

#endif
