/**
 * @file external_controller.hpp
 * @brief Lets an algorithm in another program control the robot, such as a ROS 2 node.
 */
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>

#include "pendulum/controller.hpp"

namespace pendulum::hw {

/**
 * @brief Hands the newest value from one writing to one reading thread. Neither ever waits.
 * @tparam T Value; copying it must not allocate memory.
 */
template <typename T>
class Newest {
  public:
    /// Replaces the value. Writing thread only.
    void write(const T& value) {
        slots_.at(back_) = value;
        back_ = middle_.exchange(back_ | kFresh, std::memory_order_acq_rel) & kIndex;
    }

    /// Returns the last value written, or the default value. Reading thread only.
    const T& read() {
        if ((middle_.load(std::memory_order_relaxed) & kFresh) != 0) {
            front_ = middle_.exchange(front_, std::memory_order_acq_rel) & kIndex;
        }
        return slots_.at(front_);
    }

  private:
    static constexpr std::uint8_t kFresh = 4;
    static constexpr std::uint8_t kIndex = 3;
    std::array<T, 3> slots_{};
    std::uint8_t back_ = 0;
    std::atomic<std::uint8_t> middle_{1};
    std::uint8_t front_ = 2;
};

/**
 * @brief Controller whose commands arrive from outside.
 *
 * The algorithm reads RobotState and answers with a JointCommand, as every built-in controller
 * does, so supervisor and driver treat both alike. If the last command is too old the output is
 * NaN, which makes the supervisor stop the motors.
 */
class ExternalController final : public Controller {
  public:
    /**
     * @param mode    Mode of all commands; one with another mode stops the motors.
     * @param longest Longest age of a command.
     */
    ExternalController(ControlMode mode, std::chrono::microseconds longest);

    /// Takes a command. One thread, which need not be the control thread.
    void receive(const JointCommand& command);

    JointCommand compute(const Vector<4>& state, const Reference& reference) override;
    ControlMode mode() const override { return mode_; }
    void reset() override {}

  private:
    struct Entry {
        JointCommand command;
        std::chrono::steady_clock::time_point arrival;
        bool valid = false;
    };
    ControlMode mode_;
    std::chrono::microseconds longest_;
    Newest<Entry> newest_;
};

}  // namespace pendulum::hw
