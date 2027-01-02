/**
 * @file link.hpp
 * @brief Runs the control program against a simulator in another process, such as Gazebo.
 *
 * The program sends the CAN frames of one control period over UDP and the simulator answers with
 * the frames of the drive after it has simulated that period. Both wait for each other, so the
 * result does not depend on the speed of the computer. The frames are the ones that a real CAN bus
 * would carry.
 *
 * All numbers are little-endian. A request is a header of 16 bytes and 16 bytes per frame:
 *
 * | Bytes | Header of a request | Header of an answer |
 * | --- | --- | --- |
 * | 0 to 3 | "PDL1" | "PDL1" |
 * | 4 | Number of frames | Number of frames |
 * | 5 | Bit 0: place the links hanging and restart the drive | Bit 0: stop button released |
 * | 6, 7 | Zero | Zero |
 * | 8 to 11 | Sequence number | The same number |
 * | 12 to 15 | Time to simulate [us] | Zero |
 *
 * | Bytes | Frame |
 * | --- | --- |
 * | 0 to 3 | Identifier; bit 31 set for a remote frame |
 * | 4 | Bytes used |
 * | 5 to 7 | Zero |
 * | 8 to 15 | Payload |
 *
 * An answer continues after its header with the simulated time (8 bytes, [us]) and the true state
 * (four 64-bit floats), and each of its frames is followed by its time of arrival (8 bytes).
 */
#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pendulum/hw/can_bus.hpp"
#include "pendulum/hw/file_descriptor.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/sim/odrive_model.hpp"
#include "pendulum/sim/sim_rig.hpp"

namespace pendulum::sim {

/// UDP port that simulators listen on. Only this computer can reach it.
inline constexpr std::uint16_t kLinkPort = 47360;

/// Side of the control program. Its frames leave with exchange().
class LinkClient final : public hw::can::Bus, public hw::EstopContact {
  public:
    /**
     * @param port Port of the simulator on this computer.
     * @throws std::system_error if no socket can be opened.
     */
    explicit LinkClient(std::uint16_t port = kLinkPort);

    bool write(const hw::can::Frame& frame) override;
    std::optional<hw::can::Received> read() override;
    hw::Micros now() const override { return now_; }
    bool released() override { return released_; }

    /**
     * @brief Sends the waiting frames, lets the simulator run and takes its answer.
     * @param duration Time to simulate [us]; a multiple of the simulator's step.
     * @param restart  Place the links hanging and restart the drive first.
     * @throws std::invalid_argument for a duration outside 125 to 100000 us or off the 125 us grid.
     * @throws std::runtime_error if the simulator times out or its state or time is invalid.
     */
    void exchange(hw::Micros duration, bool restart = false);

    /// True state at the end of the last exchange(); not available on a real robot.
    const Vector<4>& truth() const { return truth_; }

  private:
    hw::FileDescriptor socket_;
    std::vector<hw::can::Frame> outgoing_;
    std::deque<hw::can::Received> incoming_;
    std::uint32_t sequence_ = 0;
    hw::Micros now_ = 0;
    bool released_ = false;
    Vector<4> truth_ = Vector<4>::Zero();
};

/**
 * @brief Side of the simulator: the drive, the cable and the socket. The simulator adds the links.
 *
 * Any physics engine is connected with the same loop:
 * @code
 * if (server.waiting() && !server.poll(timeout)) { return; }   // nobody drives
 * torque = server.tick(state, step);                            // before each physics step
 * // apply the torque, simulate one step
 * server.finish(new_state);                                     // after each physics step
 * @endcode
 */
class LinkServer {
  public:
    /**
     * @param config Drive settings.
     * @param port   Port to listen on; zero picks a free one.
     * @throws std::system_error if the port cannot be used.
     */
    LinkServer(const OdriveConfig& config, std::uint16_t port = kLinkPort);
    ~LinkServer();

    /// Port in use.
    std::uint16_t port() const;

    /// True while no simulated time is owed to the program.
    bool waiting() const { return owed_ <= 0; }

    /**
     * @brief Waits for the next request.
     * @param timeout Longest wait [us].
     * @return False if none arrived.
     */
    bool poll(hw::Micros timeout);

    /// True once after a request that asked to start again. Place both links hanging.
    bool takeRestart();

    /**
     * @brief Runs the drive during one physics step.
     * @param state True state at the start of the step.
     * @param step  Length of the step [us]; a multiple of OdriveModel::kStep.
     * @return Mean torque at the links during the step [N m].
     * @throws std::invalid_argument for a non-finite state or a step off the drive clock,
     *         nonpositive or beyond the requested duration.
     */
    Vector<2> tick(const Vector<4>& state, hw::Micros step);

    /// Ends a physics step. Answers the request once its time has been simulated.
    void finish(const Vector<4>& state);

    /// Faults to inject.
    Faults faults;

  private:
    void answer(const Vector<4>& state);

    OdriveConfig config_;
    hw::FileDescriptor socket_;
    std::unique_ptr<OdriveModel> drive_;
    std::unique_ptr<SimulatedBus> bus_;
    std::vector<std::uint8_t> last_answer_;
    std::vector<std::uint8_t> peer_;  ///< Address of the program.
    std::uint32_t sequence_ = 0;
    bool restart_ = false;
    bool asked_ = false;  ///< A request waits for its answer.
    hw::Micros owed_ = 0;
};

}  // namespace pendulum::sim
