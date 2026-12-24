/**
 * @file telemetry.hpp
 * @brief Moves cycle reports from the control loop to the log file and the operator screens.
 */
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "pendulum/hw/control_loop.hpp"
#include "pendulum/hw/ring_buffer.hpp"

namespace pendulum::rig {

/// Collects reports on its own thread, so files and networks never slow the control loop.
class Telemetry {
  public:
    static constexpr int kKeepEvery = 5;  ///< Screens get every fifth cycle, 100 per second.
    static constexpr std::size_t kHistory = 1000;  ///< Reports kept for new screens.

    /// @param log_path CSV file for every cycle; empty for none. @throws std::runtime_error
    explicit Telemetry(const std::string& log_path);

    /// Hands over one report. Never waits. Control thread only.
    void publish(const hw::CycleReport& report) { queue_.push(report); }

    /**
     * @brief Waits for reports newer than a position in the stream.
     * @param next    Position to continue from; moved past the returned reports.
     * @param timeout Longest wait.
     */
    std::vector<hw::CycleReport> waitFor(std::uint64_t& next, std::chrono::milliseconds timeout);

    /// Newest report.
    hw::CycleReport latest() const;

    /// Reports lost because the disk or the computer was too slow.
    std::size_t dropped() const { return queue_.dropped(); }

  private:
    void collect(const std::stop_token& stop);

    hw::RingBuffer<hw::CycleReport, 2048> queue_;
    std::ofstream log_;
    mutable std::mutex mutex_;
    std::condition_variable arrived_;
    std::deque<hw::CycleReport> history_;
    std::uint64_t end_ = 0;  // Stream position after the newest report in the history.
    hw::CycleReport latest_;
    std::jthread thread_;  // Last, so that it stops before the rest is destroyed.
};

}  // namespace pendulum::rig
