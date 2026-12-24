#include "pendulum/rig.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace pendulum {
namespace {

/// The test rig file, with one piece of text replaced, in a temporary file.
class EditedRig {
  public:
    EditedRig(const std::string& from, const std::string& to)
        : path_(testing::TempDir() + testing::UnitTest::GetInstance()->current_test_info()->name() +
                ".json") {
        std::ifstream original(PENDULUM_RIG_FILE);
        std::stringstream text;
        text << original.rdbuf();
        std::string content = text.str();
        const std::size_t position = content.find(from);
        if (position == std::string::npos) {
            throw std::logic_error("text to replace not found: " + from);
        }
        std::ofstream(path_) << content.replace(position, from.size(), to);
    }
    ~EditedRig() { std::remove(path_.c_str()); }
    EditedRig(const EditedRig&) = delete;
    EditedRig& operator=(const EditedRig&) = delete;

    const std::string& path() const { return path_; }

  private:
    std::string path_;
};

TEST(Rig, AcceptsTheShippedFile) { EXPECT_NO_THROW(loadRig(PENDULUM_SHIPPED_RIG_FILE)); }

TEST(Rig, ReadsEveryValue) {
    const Rig rig = loadRig(PENDULUM_RIG_FILE);
    EXPECT_NEAR(SinglePendulum(rig.pendulum).inertia(), 0.00598942, 1e-8);
    EXPECT_NEAR(SinglePendulum(rig.pendulum).gravityTorque(), 0.25827, 1e-5);
    EXPECT_DOUBLE_EQ(rig.torque_limits.max(0), 0.30);
    EXPECT_DOUBLE_EQ(rig.velocity_limit, 22.0);
}

TEST(Rig, RejectsAMissingFile) { EXPECT_THROW(loadRig("no-such-file.json"), std::runtime_error); }

TEST(Rig, RejectsAMissingValue) {
    const EditedRig rig("moving_mass", "renamed_mass");
    EXPECT_THROW(loadRig(rig.path()), std::runtime_error);
}

TEST(Rig, RejectsAnInertiaThatDoesNotMatchItsParts) {
    const EditedRig rig("\"rotor_inertia\": 0.0001", "\"rotor_inertia\": 0.0002");
    EXPECT_THROW(loadRig(rig.path()), std::runtime_error);
}

TEST(Rig, RejectsAnUnphysicalLimit) {
    const EditedRig rig("\"torque_limit\": 0.3", "\"torque_limit\": -1.0");
    EXPECT_THROW(loadRig(rig.path()), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
