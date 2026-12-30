#include <gtest/gtest.h>

#include <memory>

#include "pendulum/cascade_controller.hpp"
#include "pendulum/mpc.hpp"
#include "pendulum/neural_policy.hpp"
#include "pendulum/pid.hpp"
#include "pendulum/policy_controller.hpp"

namespace pendulum {
namespace {

TEST(RealtimeDeathTest, AllocationCheckIsActive) {
    EXPECT_DEATH(
        {
            Eigen::internal::set_is_malloc_allowed(false);
            const Eigen::VectorXd allocated = Eigen::VectorXd::Zero(8);
        },
        "malloc");
}

TEST(Realtime, EveryLawRunsWithoutAllocating) {
    const DoublePendulum model({{0.23, 0.05, 8e-4, 2.3e-4, 1.4e-4, 0.019},
                                {0.087, 0.013, 8e-5, 2.7e-4, 1.4e-4, 0.018},
                                0.14});
    const TorqueLimits<2> limits{Vector<2>(0.4, 0.4)};
    TrackingController mpc(model,
                           std::make_unique<MpcLaw>(model, trackingCost(model, limits, 25.0)),
                           limits, 0.004, 0.05);
    TrackingController pid(model, std::make_unique<PidLaw>(model, 20.0, 0.004), limits, 0.004, 0.0);
    TrackingController neural(
        model, std::make_unique<NeuralLaw>(NeuralPolicy(NeuralPolicy::Weights{}, limits.max)),
        limits, 0.004, 0.05);
    PolicyNetwork network;
    network.mean = Eigen::VectorXd::Zero(16);
    network.deviation = Eigen::VectorXd::Ones(16);
    network.layers = {{Eigen::MatrixXd::Ones(32, 16), Eigen::VectorXd::Zero(32)},
                      {Eigen::MatrixXd::Ones(2, 32), Eigen::VectorXd::Zero(2)}};
    PolicyController rl(network, limits, 0.004);
    CascadeController cascade(model, limits, 0.004);
    Reference reference;
    reference.angle = Vector<2>(3.0, 0.5);

    Eigen::internal::set_is_malloc_allowed(false);
    // The first state saturates the torque and the second does not.
    const Vector<2> saturated = mpc.compute(Vector<4>(2.0, 0.5, 0.0, 0.0), reference).torque;
    const Vector<2> small = mpc.compute(Vector<4>(3.0, 0.499, 0.0, 0.0), reference).torque;
    pid.compute(Vector<4>(2.9, 0.5, 0.0, 0.0), reference);
    neural.compute(Vector<4>(2.9, 0.5, 0.0, 0.0), reference);
    rl.compute(Vector<4>(2.9, 0.5, 0.0, 0.0), reference);
    cascade.compute(Vector<4>(2.9, 0.5, 0.0, 0.0), reference);
    Eigen::internal::set_is_malloc_allowed(true);

    EXPECT_NEAR(std::abs(saturated(0)), 0.4, 1e-9);
    EXPECT_LT(small.cwiseAbs().maxCoeff(), 0.4);
}

}  // namespace
}  // namespace pendulum
