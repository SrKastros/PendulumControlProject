#include <gtest/gtest.h>

#include "pendulum/mpc.hpp"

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

TEST(Realtime, MpcComputeDoesNotAllocate) {
    LinearModel<4, 1> continuous;  // About the values of the rig.
    continuous.a << 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 82.0, -27.0, 0.0, 0.0, -78.0, 88.0, 0.0,
        0.0;
    continuous.b << 0.0, 0.0, 890.0, -860.0;
    QuadraticCost<4, 1> cost;
    cost.q = Vector<4>(33.0, 33.0, 0.25, 0.25).asDiagonal();
    cost.r << 100.0;
    MpcController<4, 1, 50> mpc(discretize(continuous, 0.002), cost,
                                {Vector<4>::Zero(), Vector<1>::Zero()}, {Vector<1>(0.1)});

    Eigen::internal::set_is_malloc_allowed(false);
    // The first state saturates the torque and the second does not.
    const Vector<1> saturated = mpc.compute(Vector<4>(0.0, 1.0, 0.0, 0.0));
    const Vector<1> small = mpc.compute(Vector<4>(0.0, 0.001, 0.0, 0.0));
    Eigen::internal::set_is_malloc_allowed(true);

    EXPECT_DOUBLE_EQ(std::abs(saturated(0)), 0.1);
    EXPECT_LT(std::abs(small(0)), 0.1);
}

}  // namespace
}  // namespace pendulum
