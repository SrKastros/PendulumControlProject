#include "telemetry.hpp"

#include <iomanip>
#include <limits>
#include <stdexcept>
#include <utility>

namespace pendulum::rig {
namespace {

const char* actionName(hw::DriveAction action) {
    switch (action) {
        case hw::DriveAction::Run:
            return "run";
        case hw::DriveAction::EnterClosedLoop:
            return "enter_closed_loop";
        case hw::DriveAction::ClearErrors:
            return "clear_errors";
        case hw::DriveAction::Estop:
            return "estop";
        case hw::DriveAction::Silent:
            return "silent";
    }
    return "unknown";
}

}  // namespace

Telemetry::Telemetry(const std::string& log_path) {
    if (!log_path.empty()) {
        log_.open(log_path);
        log_ << "time_us,upper_rad,lower_rad,upper_rad_s,lower_rad_s,upper_reference_rad,"
                "lower_reference_rad,upper_requested_nm,lower_requested_nm,upper_torque_nm,"
                "lower_torque_nm,bus_v,compute_us,mode,faults,controller,"
                "requested_mode,upper_requested_rad,lower_requested_rad,"
                "upper_requested_rad_s,lower_requested_rad_s,command_mode,"
                "upper_command_rad,lower_command_rad,upper_command_rad_s,lower_command_rad_s,"
                "upper_command_nm,lower_command_nm,drive_action\n";
        log_ << std::setprecision(std::numeric_limits<double>::max_digits10);
        if (!log_) {
            throw std::runtime_error("cannot write log file " + log_path);
        }
    }
    thread_ = std::jthread([this](const std::stop_token& stop) { collect(stop); });
}

void Telemetry::collect(const std::stop_token& stop) {
    int skipped = 0;
    bool last_round = false;
    while (!last_round) {
        last_round = stop.stop_requested();  // One more pass empties the queue.
        std::vector<hw::RobotState> kept;
        while (const auto report = queue_.pop()) {
            if (log_.is_open()) {
                log_ << report->time;
                for (const Vector<2>& pair :
                     {report->position, report->velocity, report->reference.angle,
                      report->requested.torque, report->torque}) {
                    log_ << ',' << pair(0) << ',' << pair(1);
                }
                log_ << ',' << report->bus_voltage << ',' << report->compute_time << ','
                     << hw::modeName(report->mode) << ',' << hw::faultNames(report->faults) << ','
                     << report->controller << ',' << controlModeName(report->requested.mode);
                for (const auto& pair : {report->requested.position, report->requested.velocity}) {
                    log_ << ',' << pair(0) << ',' << pair(1);
                }
                log_ << ',' << controlModeName(report->command.mode);
                for (const double field : report->command.values()) {
                    log_ << ',' << field;
                }
                log_ << ',' << actionName(report->action) << '\n';
            }
            if (++skipped >= kKeepEvery) {
                skipped = 0;
                kept.push_back(*report);
            }
        }
        if (!kept.empty()) {
            const std::scoped_lock lock(mutex_);
            for (const hw::RobotState& report : kept) {
                history_.push_back(report);
                ++end_;
            }
            while (history_.size() > kHistory) {
                history_.pop_front();
            }
        }
        arrived_.notify_all();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

std::vector<hw::RobotState> Telemetry::waitFor(std::uint64_t& next,
                                               std::chrono::milliseconds timeout) {
    std::unique_lock lock(mutex_);
    arrived_.wait_for(lock, timeout, [&] { return end_ > next; });
    const std::uint64_t oldest = end_ - history_.size();
    const auto skip = static_cast<std::ptrdiff_t>(next > oldest ? next - oldest : 0);
    std::vector<hw::RobotState> result;
    if (end_ > next) {
        result.assign(history_.begin() + skip, history_.end());
    }
    next = end_;
    return result;
}

}  // namespace pendulum::rig
