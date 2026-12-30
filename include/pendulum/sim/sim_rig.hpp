/**
 * @file sim_rig.hpp
 * @brief The complete simulated rig: links, drive, CAN bus and stop button, with faults.
 */
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <random>

#include "pendulum/hw/can_bus.hpp"
#include "pendulum/hw/can_drive.hpp"
#include "pendulum/hw/interfaces.hpp"
#include "pendulum/sim/odrive_model.hpp"
#include "pendulum/sim/plant.hpp"

namespace pendulum::sim {

/**
 * @brief CAN cable between the program and the simulated drive, with travel times and lost frames.
 *
 * Belongs to one simulation, which moves its clock.
 */
class SimulatedBus final : public hw::can::Bus {
  public:
    /**
     * @param drive  Drive at the other end; must outlive this object.
     * @param faults Faults of the bus; must outlive this object.
     * @param seed   Seed of the lost frames.
     */
    SimulatedBus(OdriveModel& drive, const Faults& faults, unsigned seed)
        : drive_(drive), faults_(faults), rng_(seed) {}

    bool write(const hw::can::Frame& frame) override;
    std::optional<hw::can::Received> read() override;
    hw::Micros now() const override { return now_; }

    /// Moves the clock and hands the frames that are due to the drive.
    void advance(hw::Micros duration);
    /// Puts the frames that the drive sent on the cable.
    void collect();

  private:
    bool lost();

    OdriveModel& drive_;
    const Faults& faults_;
    std::mt19937 rng_;
    std::deque<hw::can::Received> to_drive_;
    std::deque<hw::can::Received> from_drive_;
    hw::Micros now_ = 0;
};

/**
 * @brief Simulated rig that takes the place of the real one behind hw::MotorDrive.
 *
 * Commands pass through the real driver, hw::CanDrive, and travel as CAN frames to OdriveModel.
 * Only the cable, the drive and the links are simulated. Advance it with run().
 */
class SimRig final : public hw::MotorDrive, public hw::EstopContact {
  public:
    /**
     * @param plant  Links, moved by any physics engine; must not be null.
     * @param config Drive settings.
     * @param seed   Seed of the noise and of the random faults.
     */
    SimRig(std::unique_ptr<Plant> plant, const OdriveConfig& config, unsigned seed);

    /// Uses the equations of the model for the links.
    SimRig(const DoublePendulum& pendulum, const OdriveConfig& config, const Vector<4>& start,
           unsigned seed)
        : SimRig(std::make_unique<EquationPlant>(pendulum, start), config, seed) {}

    /// Advances links, drive and bus by the given time in steps of OdriveModel::kStep.
    void run(hw::Micros duration);

    hw::DriveFeedback feedback() override { return driver_.feedback(); }
    void send(const hw::DriveCommand& command) override { driver_.send(command); }
    bool released() override { return !faults.estop_pressed || faults.estop_to_pi_cut; }

    /// Restarts the drive processor, as a brown-out would.
    void rebootDrive() { drive_.reboot(); }

    hw::Micros now() const { return bus_.now(); }        ///< Simulated time.
    Vector<4> state() const { return plant_->state(); }  ///< True angles and speeds.
    /// True while a motor carries current.
    bool armed() const { return drive_.armed(0) || drive_.armed(1); }
    /// The simulated drive.
    const OdriveModel& drive() const { return drive_; }

    Faults faults;  ///< Faults to inject now.

    bool held = false;                         ///< Someone turns both links by hand.
    Vector<2> hand_speed = Vector<2>::Zero();  ///< [rad/s] of each link while held.

  private:
    void tick();

    std::unique_ptr<Plant> plant_;
    OdriveModel drive_;
    SimulatedBus bus_;
    hw::CanDrive driver_;
};

}  // namespace pendulum::sim
