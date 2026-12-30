// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <cstdlib>
#include "hosted/clock.hpp"
#include "robots/RobotControl.hpp"

namespace {
constexpr float kTilt = 0.05f;  // rad, nose-down
constexpr int kTiltMs = 50;
// From the current pitch, so static friction has the same sign in every case.
constexpr float kStep = 0.02f;
// Output counts: the held tilt's fade times KV, plus the 30 Hz lag.
constexpr int kDriftCounts = 150;

// Hosted sensors and clock are global: use one rig at a time.
struct Rig {
    src::Drivers drivers;
    robots::SentryControl control{&drivers};

    Rig() {
        hosted::timeMs = 0;
        hosted::sensors = {};
        control.gimbal.initialize();
    }
    ~Rig() { hosted::sensors = {}; }

    void tiltBase(float tilt) {
        hosted::sensors.gyroY = tilt / (kTiltMs * 0.001f);
        for (int i = 0; i < kTiltMs; ++i) step();
        hosted::sensors.gyroY = 0;
        step();
    }
    void step() {
        control.gimbal.refresh();
        ++hosted::timeMs;
    }
    // Noise, or the gyro counts as dead.
    void settle() {
        hosted::sensors.gyroX = hosted::sensors.gyroX > 0 ? -1e-3f : 1e-3f;
        step();
    }
    // The motor is mounted inverted, so more output lifts the nose.
    int16_t pitchOutput() {
        step();  // refresh() hands the computed voltage to the motor
        return control.hardware.pitchMotor.getOutputDesired();
    }
};

int16_t levelStepOutput() {
    Rig level;
    level.control.gimbal.setAnglesWithRates(0, level.control.gimbal.getAimPitch() + kStep, 0, 0);
    return level.pitchOutput();
}
}  // namespace

TEST(GimbalChickenModeTest, AimPitchIncludesBaseTilt) {
    Rig r;
    auto& control = r.control;
    const float level = control.gimbal.getAimPitch();
    r.tiltBase(kTilt);
    EXPECT_NEAR(control.gimbal.getAimPitch() - level, kTilt, 0.003f);
}

TEST(GimbalChickenModeTest, PitchLoopHoldsTheFrameItsSwitchSelects) {
    const int16_t levelOutput = levelStepOutput();
    Rig r;
    r.tiltBase(kTilt);
    for (int i = 0; i < 30; ++i) r.settle();
    auto& gimbal = r.control.gimbal;
    const float world = gimbal.getAimPitch(), joint = gimbal.getPitchEncoderValue();
    const float held = PITCH_HOLDS_WORLD ? world : joint, other = PITCH_HOLDS_WORLD ? joint : world;
    gimbal.setAnglesWithRates(0, held + kStep, 0, 0);
    EXPECT_NEAR(r.pitchOutput(), levelOutput, kDriftCounts);
    gimbal.setAnglesWithRates(0, other + kStep, 0, 0);
    EXPECT_GT(std::abs(r.pitchOutput() - levelOutput), 1000);
}

TEST(GimbalChickenModeTest, TiltRateFeedsForwardOnlyInChickenMode) {
    Rig r;
    hosted::sensors.gyroY = kTilt / (kTiltMs * 0.001f);
    for (int i = 0; i < 40; ++i) r.step();
    auto& gimbal = r.control.gimbal;
    EXPECT_GT(gimbal.getAimPitchRate(), 0.5f);
    const float held = PITCH_HOLDS_WORLD ? gimbal.getAimPitch() : gimbal.getPitchEncoderValue();
    gimbal.setAnglesWithRates(0, held + kStep, 0, 0);
    const int moving = r.pitchOutput();
    if (PITCH_HOLDS_WORLD) EXPECT_GT(moving, levelStepOutput() + 1000);
    else EXPECT_NEAR(moving, levelStepOutput(), kDriftCounts);
}

TEST(GimbalChickenModeTest, SetpointPathsShareWorldPrevTargetPitch) {
    Rig r;
    r.tiltBase(kTilt);
    r.control.gimbal.setAngles(0, 0.1f);
    EXPECT_NEAR(r.control.gimbal.getPrevTargetPitch(), 0.1f, 1e-6f);
    r.control.gimbal.updateMotors(0, 0.12f);
    EXPECT_NEAR(r.control.gimbal.getPrevTargetPitch(), 0.12f, 1e-6f);
    r.control.gimbal.setAnglesWithRates(0, 0.1f, 0, 0);
    EXPECT_NEAR(r.control.gimbal.getPrevTargetPitch(), 0.1f, 1e-6f);
}
