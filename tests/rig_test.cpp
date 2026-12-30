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
    const LinkParameters& lower = rig.pendulum.lower;
    EXPECT_DOUBLE_EQ(rig.pendulum.upper.mass, 0.23);
    EXPECT_DOUBLE_EQ(lower.mass, 0.087);
    EXPECT_DOUBLE_EQ(lower.com_distance, 0.013);
    EXPECT_DOUBLE_EQ(lower.com_inertia, 0.00008);
    EXPECT_DOUBLE_EQ(lower.drive_inertia, 0.00027);
    EXPECT_DOUBLE_EQ(lower.viscous_friction, 0.00014);
    EXPECT_DOUBLE_EQ(lower.coulomb_friction, 0.018);
    EXPECT_DOUBLE_EQ(rig.pendulum.upper_length, 0.14);
    EXPECT_DOUBLE_EQ(rig.pendulum.gravity, 9.81);
    EXPECT_DOUBLE_EQ(rig.lower_length, 0.11);
    EXPECT_DOUBLE_EQ(rig.gear_ratio, 3.75);
    EXPECT_DOUBLE_EQ(rig.torque_constant, 0.023);
    EXPECT_EQ(rig.torque_limits.max, Vector<2>(0.4, 0.4));
    EXPECT_DOUBLE_EQ(rig.velocity_limit, 16.0);
}

TEST(Rig, RejectsAMissingFile) { EXPECT_THROW(loadRig("no-such-file.json"), std::runtime_error); }

TEST(Rig, RejectsAMissingValue) {
    const EditedRig rig("upper_length", "renamed_length");
    EXPECT_THROW(loadRig(rig.path()), std::runtime_error);
}

TEST(Rig, RejectsUnphysicalValues) {
    const EditedRig rig("\"torque_limit\": 0.4", "\"torque_limit\": -1.0");
    EXPECT_THROW(loadRig(rig.path()), std::invalid_argument);
}

}  // namespace
}  // namespace pendulum
