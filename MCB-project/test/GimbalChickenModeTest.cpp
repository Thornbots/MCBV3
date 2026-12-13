// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <cstdlib>
#include "hosted/clock.hpp"
#include "robots/RobotControl.hpp"

// Base tilt on the sentry (README.md#base-tilt): aim pitch reports it, the pitch
// loop holds the joint, and every setpoint path keeps prevTargetPitch in one frame.
namespace {
constexpr float kTilt = 0.05f;  // rad, barrel nose-down (+ in the gimbal's down-positive sense)
constexpr int kTiltMs = 50;
// Aim offset from the current pitch, so the static-friction sign matches across cases.
constexpr float kStep = 0.02f;
// High-pass drift of the held tilt (tilt/tau = 0.025 rad/s) times KV, in output counts.
constexpr int kDriftCounts = 100;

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

// The sentry runs with PITCH_HOLDS_WORLD off: base tilt feeds the reported aim
// pitch but not the pitch loop, which held it into a ~9 Hz shake on the robot.
static_assert(!PITCH_HOLDS_WORLD, "sentry chicken mode is off until it is stable on the robot");

// A joint (encoder-frame) move needs the same effort tilted or not.
TEST(GimbalChickenModeTest, SentryPitchLoopIgnoresBaseTilt) {
    const int16_t levelOutput = levelStepOutput();
    Rig r;
    r.tiltBase(kTilt);
    const float worldPitch = r.control.gimbal.getAimPitch();
    r.control.gimbal.setAnglesWithRates(0, r.control.gimbal.getPitchEncoderValue() + kStep, 0, 0);
    EXPECT_NEAR(r.pitchOutput(), levelOutput, kDriftCounts);
    r.control.gimbal.setAngles(0, worldPitch + kStep);
    EXPECT_GT(std::abs(r.pitchOutput() - levelOutput), 1000);  // the tilt is not taken out
}

// A tilt rate is not fed forward: the planner's zero rate stays zero at the joint.
TEST(GimbalChickenModeTest, SentryTiltRateDoesNotFeedPitchLoop) {
    const int16_t levelOutput = levelStepOutput();
    Rig r;
    hosted::sensors.gyroY = kTilt / (kTiltMs * 0.001f);
    for (int i = 0; i < 10; ++i) r.step();
    EXPECT_GT(std::abs(r.control.gimbal.getAimPitchRate()), 0.5f);
    r.control.gimbal.setAnglesWithRates(0, r.control.gimbal.getPitchEncoderValue() + kStep, 0, 0);
    EXPECT_NEAR(r.pitchOutput(), levelOutput, kDriftCounts);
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
