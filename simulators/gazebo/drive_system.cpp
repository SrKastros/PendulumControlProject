/**
 * @file drive_system.cpp
 * @brief Gazebo plug-in that puts the simulated ODrive on the double pendulum.
 *
 * Gazebo computes the motion of the links. This plug-in answers `pendulum_rig --backend link`, runs
 * the drive in every physics step and applies its torque and the friction of the belts and motors.
 * While no program is connected, the motors are off and the links swing freely.
 */
#include <array>
#include <chrono>
#include <cmath>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "pendulum/hw/drive_config.hpp"
#include "pendulum/rig.hpp"
#include "pendulum/sim/coordinates.hpp"
#include "pendulum/sim/link.hpp"

namespace pendulum::gazebo {

/**
 * @brief System plug-in of the model `double_pendulum`.
 *
 * Elements in the SDF file, all optional: `<port>`, the UDP port, and `<wait>`, whether the
 * simulated time stands still while a connected program computes. With `<wait>` the result does not
 * depend on the speed of the computer.
 */
class DriveSystem final : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate,
                          public gz::sim::ISystemPostUpdate {
  public:
    /// Finds both joints, reads the settings of the robot and opens the port.
    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& events) override;

    /// Applies the torques for the next physics step.
    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override;

    /// Tells the program where the links are after the step.
    void PostUpdate(const gz::sim::UpdateInfo& info,
                    const gz::sim::EntityComponentManager& ecm) override;

  private:
    /// Absolute angles [rad] and speeds [rad/s]; empty until Gazebo has computed them.
    std::optional<Vector<4>> state(const gz::sim::EntityComponentManager& ecm) const;

    std::array<gz::sim::Joint, 2> joints_;
    std::array<LinkParameters, 2> links_;
    std::unique_ptr<sim::LinkServer> server_;
    bool wait_ = true;
    bool stepping_ = false;
    bool connected_ = false;  ///< A program sent the last request in time.
};

void DriveSystem::Configure(const gz::sim::Entity& entity,
                            const std::shared_ptr<const sdf::Element>& sdf,
                            gz::sim::EntityComponentManager& ecm,
                            gz::sim::EventManager& /*events*/) {
    const gz::sim::Model model(entity);
    constexpr std::array<const char*, 2> kNames = {"shoulder", "elbow"};
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        joints_.at(i) = gz::sim::Joint(model.JointByName(ecm, kNames.at(i)));
        if (!joints_.at(i).Valid(ecm)) {
            throw std::runtime_error("the model has no joint " + std::string(kNames.at(i)));
        }
        joints_.at(i).EnablePositionCheck(ecm);
        joints_.at(i).EnableVelocityCheck(ecm);
    }
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    const hw::RigConfig config = hw::loadRigConfig(PENDULUM_DRIVE_FILE);
    links_ = {rig.pendulum.upper, rig.pendulum.lower};
    sim::OdriveConfig drive;
    drive.can = config.drive;
    drive.tuning = hw::driveTuning(rig, config);
    const int port = sdf->Get<int>("port", sim::kLinkPort).first;
    wait_ = sdf->Get<bool>("wait", true).first;
    server_ = std::make_unique<sim::LinkServer>(drive, static_cast<std::uint16_t>(port));
}

std::optional<Vector<4>> DriveSystem::state(const gz::sim::EntityComponentManager& ecm) const {
    Vector<4> result;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const auto k = static_cast<Eigen::Index>(i);
        const auto angle = joints_.at(i).Position(ecm);
        const auto rate = joints_.at(i).Velocity(ecm);
        if (!angle || angle->empty() || !rate || rate->empty()) {
            return std::nullopt;
        }
        result(k) = angle->front();
        result(k + 2) = rate->front();
    }
    // Gazebo measures the elbow from the upper link; the motors and this project do not.
    result.head<2>() = sim::absoluteLinks(result.head<2>());
    result.tail<2>() = sim::absoluteLinks(result.tail<2>());
    return result;
}

void DriveSystem::PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) {
    stepping_ = false;
    if (info.paused) {
        return;
    }
    auto now = state(ecm);
    if (!now) {
        return;
    }
    if (server_->waiting()) {
        // The simulated time waits for a connected program, but not for ever: Gazebo must stay
        // usable after the program ends.
        constexpr hw::Micros kPatience = 250'000;
        connected_ = server_->poll(wait_ && connected_ ? kPatience : 0);
        if (server_->takeRestart()) {
            for (gz::sim::Joint& joint : joints_) {
                joint.ResetPosition(ecm, {0.0});
                joint.ResetVelocity(ecm, {0.0});
            }
            now->setZero();
        }
    }
    Vector<2> torque = Vector<2>::Zero();
    if (!server_->waiting()) {
        torque = server_->tick(
            *now, std::chrono::duration_cast<std::chrono::microseconds>(info.dt).count());
        stepping_ = true;
    }
    for (Eigen::Index k = 0; k < 2; ++k) {
        const LinkParameters& link = links_.at(static_cast<std::size_t>(k));
        const double rate = (*now)(k + 2);
        torque(k) -= link.coulomb_friction * std::tanh(rate / 0.05) + link.viscous_friction * rate;
    }
    // Both motors sit in the base, but the elbow of the model pushes back on the upper link.
    // Sending the torque of motor 2 through the shoulder as well takes that reaction away.
    const auto effort = sim::serialTorques(torque);
    joints_[0].SetForce(ecm, {effort(0)});
    joints_[1].SetForce(ecm, {effort(1)});
}

void DriveSystem::PostUpdate(const gz::sim::UpdateInfo& /*info*/,
                             const gz::sim::EntityComponentManager& ecm) {
    if (const auto now = state(ecm); now && stepping_) {
        server_->finish(*now);
    }
}

}  // namespace pendulum::gazebo

GZ_ADD_PLUGIN(pendulum::gazebo::DriveSystem, gz::sim::System,
              pendulum::gazebo::DriveSystem::ISystemConfigure,
              pendulum::gazebo::DriveSystem::ISystemPreUpdate,
              pendulum::gazebo::DriveSystem::ISystemPostUpdate)
