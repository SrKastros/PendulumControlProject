/// @file feedback_poller.hpp
/// @brief Decides when to ask the drive for data on firmware that does not send it by itself.
///
/// ODrive fw-v0.5.1 sends only the heartbeat. Angle and bus voltage must be requested, and
/// every request also feeds the drive watchdog (CANSimple::handle_can_message). Requests are
/// therefore sent only by the control loop, together with a command. After a stop they pause
/// for longer than the watchdog timeout, so the watchdog still fires if the stop frame was
/// lost. It stays latched, so asking again later is harmless. The pause is short enough that the
/// supervisor can still count the turns of the motors through it.
#pragma once

#include "pendulum/hw/types.hpp"

namespace pendulum::hw {

/// ODrive firmware versions that work with this rig.
enum class Firmware : std::uint8_t {
    V0_5_1,  ///< As Makerbase ships it: data only on request.
    V0_5_6   ///< Last official version: data sent by itself.
};

/// Requests to send in one cycle, as CAN remote frames without data.
struct FeedbackRequests {
    bool angle = false;    ///< Frame 0x00A of both axes, Get Encoder Count.
    bool current = false;  ///< Frame 0x014 of both axes, Get Iq.
    bool bus = false;      ///< Frame 0x017, Get Vbus Voltage.
};

/// @brief One object per drive. Call next() once per cycle, right after sending the action.
class FeedbackPoller {
  public:
    /// @param stop_silence Pause after a stop. Must exceed the drive watchdog timeout.
    explicit FeedbackPoller(Micros stop_silence = 28000) : stop_silence_(stop_silence) {}

    /// Returns the requests to send after a command. The current is only of interest when the drive
    /// chooses the torque by itself.
    FeedbackRequests next(const DriveCommand& command, Micros now) {
        const DriveAction action = command.action;
        const bool stopping = action == DriveAction::Estop || action == DriveAction::Silent;
        if (!stopping) {
            stopped_since_ = -1;
        } else {
            if (stopped_since_ < 0) {
                stopped_since_ = now;
            }
            if (now - stopped_since_ < stop_silence_) {
                return {};
            }
        }
        const bool bus = cycle_++ % kBusEvery == 0;
        return {true, !stopping && command.mode != ControlMode::Torque, bus};
    }

  private:
    static constexpr unsigned kBusEvery = 5;  ///< Bus voltage every fifth cycle, 20 ms.
    Micros stop_silence_;
    Micros stopped_since_ = -1;
    unsigned cycle_ = 0;
};

}  // namespace pendulum::hw
