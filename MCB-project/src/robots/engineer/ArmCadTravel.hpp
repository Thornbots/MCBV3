#pragma once

#include <cstdint>

namespace robots::engineer
{
enum class ArmCadJoint : std::uint8_t
{
    Cylindrical1Rotation,  // cylindrical_1_1
    Revolute2,            // revolute_2
    Cylindrical2Rotation,  // cylindrical_2_1
};

// CAD joint-frame radians from engineer_description at 351faca. Hardware needs
// its own actuator mapping, homing, and calibrated limits before motion.
constexpr bool isWithinArmCadTravel(ArmCadJoint joint, float positionRad)
{
    switch (joint)
    {
        case ArmCadJoint::Cylindrical1Rotation:
            return -1.66339f <= positionRad && positionRad <= 1.47821f;
        case ArmCadJoint::Revolute2:
            return -0.46568f <= positionRad && positionRad <= 1.10512f;
        case ArmCadJoint::Cylindrical2Rotation:
            return -2.58598f <= positionRad && positionRad <= 0.904683f;
    }
    return false;
}
}  // namespace robots::engineer
