/**
 * @file mujoco_plant.hpp
 * @brief The links computed by MuJoCo. Only built when CMake knows where MuJoCo is.
 */
#pragma once

#include <memory>
#include <string>

#include "pendulum/sim/plant.hpp"

struct mjModel_;
struct mjData_;

namespace pendulum::sim {

/// Links described by hardware/generated/mujoco/pendulum.xml.
class MujocoPlant final : public Plant {
  public:
    /**
     * @param path  MJCF file with the joints `shoulder` and `elbow` and one motor for each link.
     * @param start State at the start.
     * @throws std::runtime_error if MuJoCo cannot read the file or it has another structure.
     */
    explicit MujocoPlant(const std::string& path, const Vector<4>& start = Vector<4>::Zero());
    ~MujocoPlant() override;

    Vector<4> state() const override;
    void setState(const Vector<4>& state) override;
    void step(const Vector<2>& torque, double step) override;

    /// Accelerations at a state without moving, with or without dry friction [rad/s^2].
    Vector<2> acceleration(const Vector<4>& state, const Vector<2>& torque, bool dry_friction);

  private:
    struct Deleter {
        void operator()(mjModel_* model) const;
        void operator()(mjData_* data) const;
    };
    std::unique_ptr<mjModel_, Deleter> model_;
    std::unique_ptr<mjData_, Deleter> data_;
};

}  // namespace pendulum::sim
