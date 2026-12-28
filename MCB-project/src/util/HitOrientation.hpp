#pragma once

#include <cmath>
#include <cstdint>

namespace hit_orientation {
constexpr float TWO_PI = 6.2831853071795864769f;
constexpr float NO_HIT_ANGLE = 123.0f;

constexpr float armorOffset(uint8_t damagedArmorId)
{
    return damagedArmorId < 4 ? static_cast<float>(damagedArmorId) * (TWO_PI / 4.0f) : 0.0f;
}

constexpr float worldYaw(float headWorldYaw, float yawEncoder, uint8_t damagedArmorId)
{
    return headWorldYaw - yawEncoder + armorOffset(damagedArmorId);
}

inline float relativeYaw(float hitWorldYaw, float currentChassisWorldYaw)
{
    return std::remainder(hitWorldYaw - currentChassisWorldYaw, TWO_PI);
}

// UI arcs use degrees clockwise from the top of the screen, which is where the
// head points; yaw is counterclockwise radians. The arc is centred on the hit.
inline uint16_t ringStartDegrees(float hitWorldYaw, float headWorldYaw, uint16_t arcLengthDegrees)
{
    const float counterclockwise = relativeYaw(hitWorldYaw, headWorldYaw) * (360.0f / TWO_PI);
    return static_cast<uint16_t>(std::lround(720.0f - counterclockwise - arcLengthDegrees / 2.0f) % 360);
}
}
