#include "pendulum/sim/mujoco_plant.hpp"

#include <mujoco/mujoco.h>

#include <array>
#include <stdexcept>

#include "pendulum/sim/coordinates.hpp"

namespace pendulum::sim {

void MujocoPlant::Deleter::operator()(mjModel_* model) const { mj_deleteModel(model); }
void MujocoPlant::Deleter::operator()(mjData_* data) const { mj_deleteData(data); }

MujocoPlant::MujocoPlant(const std::string& path, const Vector<4>& start) {
    std::array<char, 1000> error{};
    model_.reset(mj_loadXML(path.c_str(), nullptr, error.data(), error.size()));
    if (!model_) {
        throw std::runtime_error("MuJoCo: " + std::string(error.data()));
    }
    if (model_->nq != 2 || model_->nv != 2 || model_->nu != 2 || model_->ntendon != 1 ||
        mj_name2id(model_.get(), mjOBJ_JOINT, "shoulder") != 0 ||
        mj_name2id(model_.get(), mjOBJ_JOINT, "elbow") != 1 ||
        mj_name2id(model_.get(), mjOBJ_ACTUATOR, "motor_1") != 0 ||
        mj_name2id(model_.get(), mjOBJ_ACTUATOR, "motor_2") != 1) {
        throw std::runtime_error("MuJoCo: " + path + " is not the double pendulum");
    }
    data_.reset(mj_makeData(model_.get()));
    setState(start);
}

MujocoPlant::~MujocoPlant() = default;

// MuJoCo measures the elbow from the upper link; this library uses absolute angles.
Vector<4> MujocoPlant::state() const {
    Vector<4> result;
    result.head<2>() = absoluteLinks({data_->qpos[0], data_->qpos[1]});
    result.tail<2>() = absoluteLinks({data_->qvel[0], data_->qvel[1]});
    return result;
}

void MujocoPlant::setState(const Vector<4>& state) {
    const auto angles = serialJoints(state.head<2>());
    const auto speeds = serialJoints(state.tail<2>());
    data_->qpos[0] = angles(0);
    data_->qpos[1] = angles(1);
    data_->qvel[0] = speeds(0);
    data_->qvel[1] = speeds(1);
}

void MujocoPlant::step(const Vector<2>& torque, double step) {
    data_->ctrl[0] = torque(0);
    data_->ctrl[1] = torque(1);
    model_->opt.timestep = step;
    mj_step(model_.get(), data_.get());
}

Vector<2> MujocoPlant::acceleration(const Vector<4>& state, const Vector<2>& torque,
                                    bool dry_friction) {
    const Vector<4> before = this->state();
    const double joint = model_->dof_frictionloss[0];
    const double tendon = model_->tendon_frictionloss[0];
    if (!dry_friction) {
        model_->dof_frictionloss[0] = model_->tendon_frictionloss[0] = 0.0;
    }
    setState(state);
    data_->ctrl[0] = torque(0);
    data_->ctrl[1] = torque(1);
    mj_forward(model_.get(), data_.get());
    const Vector<2> result = absoluteLinks({data_->qacc[0], data_->qacc[1]});
    model_->dof_frictionloss[0] = joint;
    model_->tendon_frictionloss[0] = tendon;
    setState(before);
    return result;
}

}  // namespace pendulum::sim
