#include "telemetry.hpp"

#include <stdexcept>
#include <utility>

namespace pendulum::rig {

Telemetry::Telemetry(const std::string& log_path) {
    if (!log_path.empty()) {
        log_.open(log_path);
        log_ << "time_us,angle_rad,speed_rad_s,requested_nm,torque_nm,bus_v,compute_us,mode,faults,"
                "controller\n";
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
        std::vector<hw::CycleReport> kept;
        hw::CycleReport newest;
        bool any = false;
        while (const auto report = queue_.pop()) {
            newest = *report;
            any = true;
            if (log_.is_open()) {
                log_ << report->time << ',' << report->angle << ',' << report->speed << ','
                     << report->requested << ',' << report->torque << ',' << report->bus_voltage
                     << ',' << report->compute_time << ',' << hw::modeName(report->mode) << ','
                     << hw::faultNames(report->faults) << ',' << report->controller << '\n';
            }
            if (++skipped >= kKeepEvery) {
                skipped = 0;
                kept.push_back(*report);
            }
        }
        if (any) {
            const std::scoped_lock lock(mutex_);
            latest_ = newest;
            for (const hw::CycleReport& report : kept) {
                history_.push_back(report);
                ++end_;
            }
            while (history_.size() > kHistory) {
                history_.pop_front();
            }
        }
        if (!kept.empty()) {
            arrived_.notify_all();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

std::vector<hw::CycleReport> Telemetry::waitFor(std::uint64_t& next,
                                                std::chrono::milliseconds timeout) {
    std::unique_lock lock(mutex_);
    arrived_.wait_for(lock, timeout, [&] { return end_ > next; });
    const std::uint64_t oldest = end_ - history_.size();
    const auto skip = static_cast<std::ptrdiff_t>(next > oldest ? next - oldest : 0);
    std::vector<hw::CycleReport> result;
    if (end_ > next) {
        result.assign(history_.begin() + skip, history_.end());
    }
    next = end_;
    return result;
}

hw::CycleReport Telemetry::latest() const {
    const std::scoped_lock lock(mutex_);
    return latest_;
}

}  // namespace pendulum::rig
