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
    EXPECT_DOUBLE_EQ(rig.pendulum.upper.mass, 0.066);
    EXPECT_DOUBLE_EQ(rig.pendulum.upper.com_inertia, 2.7e-4 + 2.5e-5);  // With the rotor.
    EXPECT_DOUBLE_EQ(rig.pendulum.lower.com_distance, 0.078);
    EXPECT_DOUBLE_EQ(rig.pendulum.lower.coulomb_friction, 0.0002);
    EXPECT_DOUBLE_EQ(rig.pendulum.upper_length, 0.15);
    EXPECT_DOUBLE_EQ(rig.lower_length, 0.2);
    EXPECT_DOUBLE_EQ(rig.torque_limits.max(0), 0.1);
    EXPECT_DOUBLE_EQ(rig.velocity_limit, 22.0);
    EXPECT_DOUBLE_EQ(rig.shoulder_travel, 2.0 * kPi);
}

TEST(Rig, RejectsAMissingFile) { EXPECT_THROW(loadRig("no-such-file.json"), std::runtime_error); }

TEST(Rig, RejectsAMissingValue) {
    const EditedRig rig("upper_length", "renamed_length");
    EXPECT_THROW(loadRig(rig.path()), std::runtime_error);
}

TEST(Rig, RejectsUnphysicalValues) {
    const EditedRig rig("\"torque_limit\": 0.1", "\"torque_limit\": -1.0");
    EXPECT_THROW(loadRig(rig.path()), std::invalid_argument);
}

TEST(Rig, RejectsACableTooShortForUpright) {
    const EditedRig rig("\"shoulder_travel_deg\": 360.0", "\"shoulder_travel_deg\": 170.0");
    EXPECT_ANY_THROW(loadRig(rig.path()));
}

}  // namespace
}  // namespace pendulum
