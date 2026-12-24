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
    LinearModel<2, 1> continuous;
    continuous.a << 0.0, 1.0, 35.0, 0.0;
    continuous.b << 0.0, 100.0;
    QuadraticCost<2, 1> cost;
    cost.q << 10.0, 0.0, 0.0, 0.1;
    cost.r << 1.0;
    MpcController<2, 1, 50> mpc(discretize(continuous, 0.002), cost,
                                {Vector<2>::Zero(), Vector<1>::Zero()}, {Vector<1>(0.5)});

    Eigen::internal::set_is_malloc_allowed(false);
    // The first state saturates the torque and the second does not.
    const Vector<1> saturated = mpc.compute(Vector<2>(1.0, 0.0));
    const Vector<1> small = mpc.compute(Vector<2>(0.01, 0.0));
    Eigen::internal::set_is_malloc_allowed(true);

    EXPECT_DOUBLE_EQ(saturated(0), -0.5);
    EXPECT_LT(std::abs(small(0)), 0.5);
}

}  // namespace
}  // namespace pendulum
