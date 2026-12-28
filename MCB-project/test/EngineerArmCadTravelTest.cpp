#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "robots/engineer/ArmCadTravel.hpp"

namespace
{
using robots::engineer::ArmCadJoint;
using robots::engineer::isWithinArmCadTravel;

struct CadTravelCase
{
    ArmCadJoint joint;
    float lowerRad;
    float upperRad;
};

class EngineerArmCadTravelTest : public testing::TestWithParam<CadTravelCase>
{
};

TEST_P(EngineerArmCadTravelTest, AcceptsInteriorAndEndpoints)
{
    const auto [joint, lowerRad, upperRad] = GetParam();
    EXPECT_TRUE(isWithinArmCadTravel(joint, 0.0f));
    EXPECT_TRUE(isWithinArmCadTravel(joint, lowerRad));
    EXPECT_TRUE(isWithinArmCadTravel(joint, upperRad));
}

TEST_P(EngineerArmCadTravelTest, RejectsAdjacentOutOfRangeAndNonfinitePositions)
{
    const auto [joint, lowerRad, upperRad] = GetParam();
    constexpr float infinity = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(isWithinArmCadTravel(joint, std::nextafter(lowerRad, -infinity)));
    EXPECT_FALSE(isWithinArmCadTravel(joint, std::nextafter(upperRad, infinity)));
    EXPECT_FALSE(isWithinArmCadTravel(joint, -infinity));
    EXPECT_FALSE(isWithinArmCadTravel(joint, infinity));
    EXPECT_FALSE(isWithinArmCadTravel(joint, std::numeric_limits<float>::quiet_NaN()));
}

INSTANTIATE_TEST_SUITE_P(
    EngineerArm,
    EngineerArmCadTravelTest,
    testing::Values(
        CadTravelCase{ArmCadJoint::Cylindrical1Rotation, -1.66339f, 1.47821f},
        CadTravelCase{ArmCadJoint::Revolute2, -0.46568f, 1.10512f},
        CadTravelCase{ArmCadJoint::Cylindrical2Rotation, -2.58598f, 0.904683f}));

TEST(EngineerArmCadJointTest, RejectsUnknownJoint)
{
    EXPECT_FALSE(isWithinArmCadTravel(static_cast<ArmCadJoint>(255), 0.0f));
}
}  // namespace
