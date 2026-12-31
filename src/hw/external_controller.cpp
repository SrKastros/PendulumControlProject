#include "pendulum/hw/external_controller.hpp"

#include <limits>

namespace pendulum::hw {

ExternalController::ExternalController(ControlMode mode, std::chrono::microseconds longest)
    : mode_(mode), longest_(longest) {}

void ExternalController::receive(const JointCommand& command) {
    newest_.write({command, std::chrono::steady_clock::now(), true});
}

JointCommand ExternalController::compute(const Vector<4>& /*state*/,
                                         const Reference& /*reference*/) {
    const Entry& entry = newest_.read();
    if (entry.valid && std::chrono::steady_clock::now() - entry.arrival <= longest_) {
        return entry.command;
    }
    JointCommand none;
    none.mode = mode_;
    none.torque.setConstant(std::numeric_limits<double>::quiet_NaN());
    return none;
}

}  // namespace pendulum::hw
