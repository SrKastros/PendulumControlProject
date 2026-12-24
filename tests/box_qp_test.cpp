#include "pendulum/box_qp.hpp"

#include <gtest/gtest.h>

namespace pendulum {
namespace {

constexpr int kSize = 12;

TEST(BoxQp, WithoutActiveBoundsSolvesTheLinearSystem) {
    const Matrix<kSize, kSize> root = Matrix<kSize, kSize>::Random();
    const Matrix<kSize, kSize> h = root * root.transpose() + 0.1 * Matrix<kSize, kSize>::Identity();
    const Vector<kSize> g = Vector<kSize>::Random();
    const Vector<kSize> bound = Vector<kSize>::Constant(1e3);
    const auto result = solveBoxQp<kSize>(h, g, -bound, bound, Vector<kSize>::Zero());
    ASSERT_TRUE(result.converged);
    EXPECT_LT((h * result.solution + g).norm(), 1e-7);
}

TEST(BoxQp, SatisfiesTheOptimalityConditionsWithActiveBounds) {
    int active = 0;
    for (int trial = 0; trial < 500; ++trial) {
        const Matrix<kSize, kSize> root = Matrix<kSize, kSize>::Random();
        const Matrix<kSize, kSize> h =
            root * root.transpose() + 1e-2 * Matrix<kSize, kSize>::Identity();
        const Vector<kSize> g = 5.0 * Vector<kSize>::Random();
        const Vector<kSize> lower = Vector<kSize>::Constant(-0.4);
        const Vector<kSize> upper = Vector<kSize>::Constant(0.7);
        const auto result = solveBoxQp<kSize>(h, g, lower, upper, Vector<kSize>::Random());
        ASSERT_TRUE(result.converged);

        const Vector<kSize> gradient = h * result.solution + g;
        for (int i = 0; i < kSize; ++i) {
            const double z = result.solution(i);
            ASSERT_GE(z, lower(i));
            ASSERT_LE(z, upper(i));
            if (z == lower(i)) {
                EXPECT_GE(gradient(i), -1e-7);
                ++active;
            } else if (z == upper(i)) {
                EXPECT_LE(gradient(i), 1e-7);
                ++active;
            } else {
                EXPECT_NEAR(gradient(i), 0.0, 1e-7);
            }
        }
    }
    EXPECT_GT(active, 500);
}

}  // namespace
}  // namespace pendulum
