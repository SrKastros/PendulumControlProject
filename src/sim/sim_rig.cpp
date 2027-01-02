#include "pendulum/sim/sim_rig.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace pendulum::sim {
namespace {

using hw::Micros;
namespace can = hw::can;

constexpr double kSeconds = 1e-6 * static_cast<double>(OdriveModel::kStep);
constexpr Micros kFrameDelay = 250;  // Guess: bus time plus both drivers.
constexpr Micros kFrameTime = 125;   // One frame at 1 Mbit/s, rounded up.

}  // namespace

bool SimulatedBus::lost() {
    return faults_.frame_loss > 0.0 &&
           std::uniform_real_distribution<>(0.0, 1.0)(rng_) < faults_.frame_loss;
}

bool SimulatedBus::write(const can::Frame& frame) {
    const bool stop =
        !frame.remote && (frame.id & 0x1FU) == static_cast<std::uint32_t>(can::Command::Estop);
    if (faults_.to_drive_cut || (stop && faults_.stop_frames_lost) || lost()) {
        return true;  // The sender does not notice.
    }
    // Frames follow each other on the wire.
    const Micros free = to_drive_.empty() ? 0 : to_drive_.back().time + kFrameTime;
    to_drive_.push_back({frame, std::max(now_ + kFrameDelay, free)});
    return true;
}

std::optional<can::Received> SimulatedBus::read() {
    if (from_drive_.empty() || from_drive_.front().time > now_) {
        return std::nullopt;
    }
    const can::Received result = from_drive_.front();
    from_drive_.pop_front();
    return result;
}

void SimulatedBus::advance(Micros duration) {
    now_ += duration;
    while (!to_drive_.empty() && to_drive_.front().time <= now_) {
        drive_.receive(to_drive_.front().frame);
        to_drive_.pop_front();
    }
}

void SimulatedBus::collect() {
    for (const can::Frame& frame : drive_.takeOutbox()) {
        if (!faults_.from_drive_cut && !lost()) {
            from_drive_.push_back({frame, now_ + kFrameDelay});
        }
    }
}

SimRig::SimRig(std::unique_ptr<Plant> plant, const OdriveConfig& config, unsigned seed)
    : plant_(std::move(plant)),
      drive_(config,
             plant_ ? Vector<2>(plant_->state().head<2>())
                    : throw std::invalid_argument("a simulated rig needs links"),
             seed),
      bus_(drive_, faults, seed + 1),
      driver_(bus_, config.can) {}

void SimRig::run(Micros duration) {
    if (duration < 0 || duration % OdriveModel::kStep != 0 ||
        duration > std::numeric_limits<Micros>::max() - now()) {
        throw std::invalid_argument("simulated duration must fit the clock and the drive step");
    }
    for (const Micros end = now() + duration; now() < end;) {
        tick();
    }
}

void SimRig::tick() {
    bus_.advance(OdriveModel::kStep);
    const Vector<4> before = plant_->state();
    const Vector<2> torque = drive_.tick(before.head<2>(), faults) + faults.push;
    if (held) {
        Vector<4> state;
        state << before.head<2>() + hand_speed * kSeconds, hand_speed;
        plant_->setState(state);
    } else {
        plant_->step(torque, kSeconds);
        if (faults.axes[0].blocked || faults.axes[1].blocked) {
            Vector<4> state = plant_->state();
            for (Eigen::Index i = 0; i < 2; ++i) {
                if (faults.axes.at(static_cast<std::size_t>(i)).blocked) {
                    state(i) = before(i);
                    state(i + 2) = 0.0;
                }
            }
            plant_->setState(state);
        }
    }
    bus_.collect();
}

}  // namespace pendulum::sim
