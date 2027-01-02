#include "pendulum/drive_law.hpp"

#include <algorithm>

#include "validation.hpp"

namespace pendulum {

double AxisLaw::update(const AxisSetpoint& setpoint, double position, double velocity,
                       const AxisTuning& tuning, double step) {
    double torque = setpoint.torque;
    double speed_error = 0.0;
    const bool regulates_speed = setpoint.mode != ControlMode::Torque;
    if (regulates_speed) {
        double wanted = setpoint.velocity;
        if (setpoint.mode == ControlMode::Position) {
            wanted += tuning.position_gain * (setpoint.position - position);
        }
        wanted = std::clamp(wanted, -tuning.speed_limit, tuning.speed_limit);
        speed_error = wanted - velocity;
        torque += tuning.velocity_gain * speed_error + integral_;
    } else {
        // Speed limiter of the torque mode.
        torque = std::clamp(torque, (-tuning.speed_limit - velocity) * tuning.velocity_gain,
                            (tuning.speed_limit - velocity) * tuning.velocity_gain);
    }
    const double limited = std::clamp(torque, -tuning.torque_limit, tuning.torque_limit);

    if (!regulates_speed) {
        integral_ = 0.0;
    } else if (limited != torque) {
        // The firmware lets the integral fade by 1 % per period of 125 us while it is limited.
        integral_ *= std::max(0.0, 1.0 - 80.0 * step);
    } else {
        integral_ += tuning.integrator_gain * step * speed_error;
    }
    return limited;
}

DriveStage::DriveStage(const DriveTuning& tuning) : tuning_(tuning) {
    detail::requirePositive(tuning.gear_ratio, "gear ratio");
    detail::requirePositive(tuning.torque_constant, "torque constant");
    for (const AxisTuning& axis : tuning.axes) {
        detail::requireNonNegative(axis.position_gain, "position gain");
        detail::requirePositive(axis.velocity_gain, "velocity gain");
        detail::requireNonNegative(axis.integrator_gain, "integrator gain");
        detail::requirePositive(axis.speed_limit, "drive speed limit");
        detail::requirePositive(axis.torque_limit, "drive torque limit");
    }
}

Vector<2> DriveStage::torque(const JointCommand& command, const Vector<4>& state, double step) {
    detail::requirePositive(step, "drive step");
    if (!validControlMode(static_cast<int>(command.mode)) || !command.allFinite() ||
        !state.allFinite()) {
        throw std::invalid_argument("drive requires a valid mode and finite command and state");
    }
    const double turns = tuning_.gear_ratio / (2.0 * kPi);  // Motor turns per radian of the link.
    Vector<2> result;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
        const auto k = static_cast<Eigen::Index>(i);
        const AxisSetpoint setpoint{command.mode, turns * command.position(k),
                                    turns * command.velocity(k),
                                    command.torque(k) / tuning_.gear_ratio};
        result(k) =
            tuning_.gear_ratio * axes_.at(i).update(setpoint, turns * state(k),
                                                    turns * state(k + 2), tuning_.axes.at(i), step);
    }
    return result;
}

void DriveStage::reset() {
    for (AxisLaw& axis : axes_) {
        axis.reset();
    }
}

}  // namespace pendulum
