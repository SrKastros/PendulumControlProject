/**
 * @file controller.hpp
 * @brief Interface that every controller implements.
 */
#pragma once

#include "pendulum/command.hpp"
#include "pendulum/double_pendulum.hpp"
#include "pendulum/types.hpp"

namespace pendulum {

/**
 * @brief A feedback controller that runs once per fixed control period.
 *
 * The simulator and the hardware loop only know this interface, so PID, MPC and a learned policy
 * can be swapped without changing either.
 */
class Controller {
  public:
    virtual ~Controller() = default;

    /**
     * @brief Computes the command to hold until the next call.
     * @param state     Measured or estimated state, with the same count of turns as the reference.
     * @param reference Where the links should be now.
     * @return Command in the mode of mode(), or NaN if the controller failed, which makes the
     *         safety supervisor stop the motors.
     */
    virtual JointCommand compute(const Vector<4>& state, const Reference& reference) = 0;

    /// Mode of every command of this controller. It never changes.
    virtual ControlMode mode() const { return ControlMode::Torque; }

    /// Clears all memory of past calls. Call it before each run.
    virtual void reset() = 0;
};

}  // namespace pendulum
