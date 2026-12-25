// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "util/MuzzleSpeedTrim.hpp"

namespace {
src::MuzzleSpeedTrim makeTrim() { return src::MuzzleSpeedTrim{{22.0f, 0.70f, 1.05f, 0.3f, 11.0f, 35.2f}}; }

// A plant whose muzzle speed is proportional to the RPM scale.
void fire(src::MuzzleSpeedTrim& trim, float mpsAtBase, uint32_t& stamp, int shots) {
    for (int i = 0; i < shots; ++i) trim.observe(++stamp, mpsAtBase * trim.scale());
}
}  // namespace

TEST(MuzzleSpeedTrimTest, PredictsTargetUntilAShotIsSeen) {
    auto trim = makeTrim();
    EXPECT_FLOAT_EQ(trim.scale(), 1.0f);
    EXPECT_FLOAT_EQ(trim.predictedMps(), 22.0f);
    EXPECT_EQ(trim.shotsSeen(), 0u);
}

// The sentry measured 26 m/s at base RPM on 2026-12-13.
TEST(MuzzleSpeedTrimTest, FastLauncherTrimsDownToTarget) {
    auto trim = makeTrim();
    uint32_t stamp = 0;
    fire(trim, 26.0f, stamp, 1);
    EXPECT_NEAR(trim.scale(), 22.0f / 26.0f, 1e-4f);
    EXPECT_NEAR(trim.predictedMps(), 22.0f, 1e-3f);
    fire(trim, 26.0f, stamp, 10);
    EXPECT_NEAR(26.0f * trim.scale(), 22.0f, 0.05f);
}

TEST(MuzzleSpeedTrimTest, SlowLauncherRaisesOnlyToMaxScale) {
    auto trim = makeTrim();
    uint32_t stamp = 0;
    fire(trim, 18.0f, stamp, 20);
    EXPECT_FLOAT_EQ(trim.scale(), 1.05f);
    EXPECT_NEAR(trim.predictedMps(), 18.0f * 1.05f, 0.05f);
}

TEST(MuzzleSpeedTrimTest, IgnoresRepeatedStampsZeroStampAndImplausibleSpeeds) {
    auto trim = makeTrim();
    EXPECT_FALSE(trim.observe(0, 26.0f));
    EXPECT_TRUE(trim.observe(5, 26.0f));
    const float scale = trim.scale();
    EXPECT_FALSE(trim.observe(5, 40.0f));   // same launch message read again
    EXPECT_FALSE(trim.observe(6, 0.0f));    // no launch speed
    EXPECT_FALSE(trim.observe(7, 60.0f));   // corrupt
    EXPECT_FLOAT_EQ(trim.scale(), scale);
    EXPECT_EQ(trim.shotsSeen(), 1u);
}

// One noisy shot moves the estimate by alpha, not all the way.
TEST(MuzzleSpeedTrimTest, SmoothsNoisyShots) {
    auto trim = makeTrim();
    uint32_t stamp = 0;
    fire(trim, 22.0f, stamp, 10);
    EXPECT_NEAR(trim.scale(), 1.0f, 1e-3f);
    trim.observe(++stamp, 24.0f * trim.scale());
    EXPECT_NEAR(trim.predictedMps(), 22.0f, 0.05f);
    EXPECT_NEAR(trim.scale(), 22.0f / (22.0f + 0.3f * 2.0f), 1e-3f);
}
