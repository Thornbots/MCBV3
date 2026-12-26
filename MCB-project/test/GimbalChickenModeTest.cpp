// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <cstdlib>
#include "hosted/clock.hpp"
#include "robots/RobotControl.hpp"

// Base tilt on the sentry (README.md#base-tilt): aim pitch reports it, the pitch loop holds
// the barrel against it while PITCH_HOLDS_WORLD is on, and setpoint paths share one frame.
namespace {
constexpr float kTilt = 0.05f;  // rad, barrel nose-down (+ in the gimbal's down-positive sense)
constexpr int kTiltMs = 50;
// Aim offset from the current pitch, so the static-friction sign matches across cases.
constexpr float kStep = 0.02f;
// The held tilt fades at tilt/tau = 0.025 rad/s; times KV and the 30 Hz lag, in output counts.
constexpr int kDriftCounts = 150;

// One firmware instance; hosted sensors and clock are global, so use one rig at a time.
struct Rig {
    src::Drivers drivers;
    robots::SentryControl control{&drivers};

    Rig() {
        hosted::timeMs = 0;
        hosted::sensors = {};
        control.gimbal.initialize();
    }
    ~Rig() { hosted::sensors = {}; }

    // Pitches the yaw link nose-down by kTilt over kTiltMs (IMU +y, PITCH_UP_SIGN -1).
    void tiltBase(float tilt) {
        hosted::sensors.gyroY = tilt / (kTiltMs * 0.001f);
        for (int i = 0; i < kTiltMs; ++i) step();
        hosted::sensors.gyroY = 0;
        step();  // settle the tilt rate to zero
    }
    void step() {
        control.gimbal.refresh();
        ++hosted::timeMs;
    }
    // A still base, with enough gyro noise that the reading is not taken for a dead gyro.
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

// Pitch output for a kStep move on a level base, where world and joint pitch agree.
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

// Holding a world pitch on a tilted base needs the joint to move by the tilt, so asking for
// the current world pitch plus kStep takes the same effort tilted or not. With chicken
// mode off the joint is held instead, and the same is true of the encoder pitch.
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

// A nose-down tilt rate drives the joint nose-up only while chicken mode is on.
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

// The patrol/joystick path and the planner path keep prevTargetPitch in world pitch,
// so the stick, mouse and hosted setpoint never mix it with the encoder frame.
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
