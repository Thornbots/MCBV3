#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <util/BaseTilt.hpp>

namespace {
constexpr float kForward[3] = {1, 0, 0};
constexpr float kDt = 0.001f;
constexpr float kPi = 3.14159265f;
constexpr float kDeg = kPi / 180;
constexpr BaseTiltTuning kTuning{2.0f, 30.0f, 5 * kDeg};  // BASE_TILT

BaseTilt make() { return BaseTilt(kForward, -1.0f, kTuning); }
// Turns the head by `angle` over 0.3 s with a gyro `leak` rad off the yaw axis.
void turn(BaseTilt& tilt, float angle, float leak) {
    for (int i = 0; i < 300; ++i) {
        const float rate = angle / 0.15f * std::pow(std::sin(kPi * (i + 0.5f) / 300), 2);
        tilt.update(0, leak * rate, rate, kDt);
    }
}
// Real gyro noise: some axis changes every tick.
void settle(BaseTilt& tilt, float seconds) {
    for (int i = 0; i < seconds / kDt; ++i) tilt.update(i % 2 ? 1e-3f : -1e-3f, 0, 0, kDt);
}
}  // namespace

// A 3 deg nose-down pitch (IMU +y) reads +3 deg in a down-positive encoder sense.
TEST(BaseTilt, TracksFastPitchInEncoderSense) {
    BaseTilt tilt = make();
    const float rate = 3 * kDeg / 0.05f;
    for (int i = 0; i < 50; ++i) tilt.update(0, rate, 0, kDt);
    EXPECT_NEAR(tilt.angle, 3 * kDeg, 0.002f);
    EXPECT_GT(tilt.rate, 0.9f * rate);
}

// Roll about the barrel axis, or yaw while level, does not tilt the barrel.
TEST(BaseTilt, IgnoresRollAndLevelYaw) {
    BaseTilt roll = make(), yaw = make();
    for (int i = 0; i < 50; ++i) {
        roll.update(1.0f, 0, 0, kDt);
        yaw.update(0, 0, 10.0f, kDt);
    }
    EXPECT_NEAR(roll.angle, 0.0f, 1e-4f);
    EXPECT_NEAR(yaw.angle, 0.0f, 1e-4f);
}

// A held tilt decays, and a gyro bias settles at bias times tau.
TEST(BaseTilt, FadesHeldTiltAndBias) {
    BaseTilt tilt = make();
    for (int i = 0; i < 50; ++i) tilt.update(0, 1.0f, 0, kDt);
    for (int i = 0; i < 20000; ++i) tilt.update(i % 2 ? 1e-3f : 0, 0.001f, 0, kDt);
    EXPECT_NEAR(tilt.angle, 0.002f, 0.001f);
}

// Five minutes of gyro bias, then a head turn. The old filter kept the drift, about
// 8 deg here, and showed it as tilt on every turn (2026-12-06 bag).
TEST(BaseTilt, DriftDoesNotAppearWhenTheHeadTurns) {
    BaseTilt tilt = make();
    for (int i = 0; i < 300000; ++i) tilt.update(i % 2 ? 1e-3f : -1e-3f, 0.0005f, 0, kDt);
    turn(tilt, kPi / 2, 0);
    EXPECT_LT(std::abs(tilt.angle), 0.2f * kDeg);
}

// A gyro 5 deg off the yaw axis reads each turn as tilt until the first turns teach it.
TEST(BaseTilt, LearnsAMisalignedGyro) {
    BaseTilt tilt = make();
    turn(tilt, kPi / 2, 5 * kDeg);
    EXPECT_LT(std::abs(tilt.angle), 3 * kDeg);  // about 5 deg unlearned
    turn(tilt, -kPi / 2, 5 * kDeg);
    settle(tilt, 10);
    turn(tilt, kPi / 2, 5 * kDeg);
    EXPECT_LT(std::abs(tilt.angle), 0.6f * kDeg);
}

// What it learned about turns must not hide a real tilt.
TEST(BaseTilt, StillSeesTiltAfterLearning) {
    BaseTilt tilt = make();
    for (int i = 0; i < 4; ++i) turn(tilt, i % 2 ? -kPi / 2 : kPi / 2, 5 * kDeg);
    settle(tilt, 10);
    for (int i = 0; i < 50; ++i) tilt.update(0, 3 * kDeg / 0.05f, 0, kDt);
    EXPECT_NEAR(tilt.angle, 3 * kDeg, 0.3f * kDeg);
}

// Sim's worst braking dip, 4 deg over 0.3 s, against #162's 1 deg.
TEST(BaseTilt, HoldAngleFollowsABrakingDip) {
    BaseTilt tilt = make();
    const float w = kPi / 0.3f, half = 2.0f * kDeg;
    float worst = 0;
    for (int i = 0; i < 1000; ++i) {
        tilt.update(i % 2 ? 1e-3f : 0, i < 300 ? half * w * std::sin(w * i * kDt) : 0.0f, 0, kDt);
        worst = std::max(worst, std::abs(tilt.angle - tilt.holdAngle));
    }
    EXPECT_LT(worst, 0.2f * kDeg);
}

// Missing data: NaN or infinity adds nothing, and the held tilt fades.
TEST(BaseTilt, NonFiniteReadingsFadeOut) {
    BaseTilt tilt = make();
    for (int i = 0; i < 50; ++i) tilt.update(0, 1.0f, 0, kDt);
    const float before = tilt.holdAngle;
    tilt.update(std::numeric_limits<float>::quiet_NaN(), 0, 0, kDt);
    EXPECT_FALSE(tilt.live);
    EXPECT_NEAR(tilt.holdAngle, before, 1 * kDeg);
    for (int i = 0; i < 8000; ++i) tilt.update(0, std::numeric_limits<float>::infinity(), 0, kDt);
    EXPECT_NEAR(tilt.holdAngle, 0, 0.1f * kDeg);
    settle(tilt, 0.01f);
    EXPECT_TRUE(tilt.live);
}

// Stale data: a gyro stuck at 1 rad/s stops counting after 50 ms, then fades.
TEST(BaseTilt, FrozenReadingsFadeOut) {
    BaseTilt tilt = make();
    float worst = 0;
    for (int i = 0; i < 10000; ++i) {
        tilt.update(0.2f, 1.0f, 0.3f, kDt);
        worst = std::max(worst, std::abs(tilt.holdAngle));
    }
    EXPECT_FALSE(tilt.live);
    EXPECT_LT(worst, 3.1f * kDeg);
    EXPECT_NEAR(tilt.holdAngle, 0, 0.1f * kDeg);
}

// Wrong data: however large the reading, the pitch loop corrects at most 5 deg.
TEST(BaseTilt, HoldIsLimited) {
    BaseTilt tilt = make();
    for (int i = 0; i < 500; ++i) tilt.update(i % 2 ? 1e-3f : 0, 2.0f, 0, kDt);
    EXPECT_GT(tilt.angle, 20 * kDeg);
    EXPECT_NEAR(tilt.holdAngle, 5 * kDeg, 0.01f * kDeg);
    EXPECT_NEAR(tilt.holdRate, 0, 0.01f);
}
