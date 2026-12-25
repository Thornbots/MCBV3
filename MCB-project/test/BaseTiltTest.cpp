#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <util/BaseTilt.hpp>

namespace {
constexpr float kForward[3] = {1, 0, 0};
constexpr float kDt = 0.001f;
constexpr float kHoldHz = 3.0f;  // BASE_TILT_HOLD_HZ
constexpr float kPi = 3.14159265f;
constexpr float kDeg = kPi / 180;
}

// A 3 deg nose-down pitch (IMU +y) reads +3 deg in a down-positive encoder sense.
TEST(BaseTilt, TracksFastPitchInEncoderSense) {
    BaseTilt tilt(kForward, -1.0f, 2.0f, kHoldHz);
    const float rate = 0.0523599f / 0.05f;
    for (int i = 0; i < 50; ++i) tilt.update(0, rate, 0, kDt);
    EXPECT_NEAR(tilt.angle, 0.0523599f, 0.002f);
    EXPECT_GT(tilt.rate, 0.9f * rate);
}

// Roll about the barrel axis, or yaw while level, does not tilt the barrel.
TEST(BaseTilt, IgnoresRollAndLevelYaw) {
    BaseTilt roll(kForward, -1.0f, 2.0f, kHoldHz), yaw(kForward, -1.0f, 2.0f, kHoldHz);
    for (int i = 0; i < 50; ++i) {
        roll.update(1.0f, 0, 0, kDt);
        yaw.update(0, 0, 10.0f, kDt);
    }
    EXPECT_NEAR(roll.angle, 0.0f, 1e-4f);
    EXPECT_NEAR(yaw.angle, 0.0f, 1e-4f);
}

// A held tilt or constant gyro bias decays into the encoder frame.
TEST(BaseTilt, HighPassesHeldTiltAndBias) {
    BaseTilt tilt(kForward, -1.0f, 2.0f, kHoldHz);
    for (int i = 0; i < 50; ++i) tilt.update(0, 1.0f, 0, kDt);
    for (int i = 0; i < 20000; ++i) tilt.update(0, 0.001f, 0, kDt);
    EXPECT_NEAR(tilt.angle, 0.002f, 0.002f);
}

// The hold outputs pass a third of a 9 Hz shake; the raw tilt passes all of it.
TEST(BaseTilt, HoldOutputsAttenuateShake) {
    BaseTilt tilt(kForward, -1.0f, 2.0f, kHoldHz);
    const float w = 2 * kPi * 9.0f, amplitude = 0.5f * kDeg;
    float raw = 0, rawRate = 0, held = 0, heldRate = 0;
    for (int i = 0; i < 12000; ++i) {
        tilt.update(0, amplitude * w * std::cos(w * i * kDt), 0, kDt);
        if (i < 10000) continue;
        raw = std::max(raw, std::abs(tilt.angle));
        rawRate = std::max(rawRate, std::abs(tilt.rate));
        held = std::max(held, std::abs(tilt.holdAngle));
        heldRate = std::max(heldRate, std::abs(tilt.holdRate));
    }
    EXPECT_NEAR(raw, amplitude, 0.05f * amplitude);
    EXPECT_LT(held, 0.35f * raw);
    EXPECT_LT(heldRate, 0.35f * rawRate);
}

// Sim's worst braking dip, 4 deg, over 0.3 s: the lag alone costs under #162's 1 deg.
TEST(BaseTilt, HoldAngleFollowsABrakingDip) {
    BaseTilt tilt(kForward, -1.0f, 2.0f, kHoldHz);
    const float w = kPi / 0.3f, half = 2.0f * kDeg;
    float worst = 0;
    for (int i = 0; i < 1000; ++i) {
        tilt.update(0, i < 300 ? half * w * std::sin(w * i * kDt) : 0.0f, 0, kDt);
        worst = std::max(worst, std::abs(tilt.angle - tilt.holdAngle));
    }
    EXPECT_LT(worst, 1.0f * kDeg);
    EXPECT_GT(worst, 0.5f * kDeg);  // the lag is real; it is the price of the filter
}
