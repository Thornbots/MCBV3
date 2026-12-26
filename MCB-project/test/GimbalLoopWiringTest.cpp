// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include "hosted/clock.hpp"
#include "robots/RobotControl.hpp"
#include "test/control/GimbalLoop.hpp"
#include "test/control/SentryParameters.hpp"

// The control sim (README.md#control-sim) repeats GimbalSubsystem's wiring around
// the shipped controllers. Run both on one plant: their CAN commands must agree.
namespace {
using namespace control_sim;

void feed(tap::motor::DjiMotor& motor, double angle, int rpm) {
    const double turn = angle / (2 * kPi);
    const auto ticks = static_cast<uint16_t>((turn - std::floor(turn)) * 8192);
    modm::can::Message message(motor.getMotorIdentifier(), 8);
    const auto speed = static_cast<uint16_t>(static_cast<int16_t>(rpm));
    const uint8_t bytes[8] = {static_cast<uint8_t>(ticks >> 8), static_cast<uint8_t>(ticks),
                              static_cast<uint8_t>(speed >> 8), static_cast<uint8_t>(speed), 0, 0, 25, 0};
    std::copy(bytes, bytes + 8, message.data);
    motor.processMessage(message);
}
}  // namespace

TEST(GimbalLoopWiring, SimMatchesGimbalSubsystem) {
    hosted::timeMs = 0;
    hosted::sensors = {};
    src::Drivers drivers;
    robots::SentryControl control{&drivers};
    control.gimbal.initialize();
    auto& yawMotor = control.hardware.yawMotor;
    auto& pitchMotor = control.hardware.pitchMotor;

    GimbalPlant plant{PlantParams{}};
    GimbalFirmware sim{LoopConfig{}};
    double yawTurns = 0;
    int worstYaw = 0, worstPitch = 0, largestYaw = 0, largestPitch = 0;
    for (int n = 0; n < 6000; ++n) {
        const double s = n * kTick;
        Drive d;
        d.pitch = 0.08 + 0.05 * std::sin(2 * kPi * s);
        d.pitchRate = 0.05 * 2 * kPi * std::cos(2 * kPi * s);
        d.yaw = 0.4 * std::sin(4 * s);
        d.yawRate = 1.6 * std::cos(4 * s);
        d.baseMoment = 8 * std::sin(9 * s);
        d.chassisRate = -4 * std::sin(0.7 * s);

        Feedback f = plant.feedback();
        const Imu imu = plant.imu();
        yawTurns = f.yawEncoder * YAW_TOTAL_RATIO;
        // The pitch motor is mounted inverted; its encoder zero is PITCH_OFFSET.
        feed(yawMotor, yawTurns, static_cast<int>(f.yawRpm));
        feed(pitchMotor, -(f.pitchEncoder + PITCH_OFFSET) * PITCH_RATIO, -static_cast<int>(f.pitchRpm));
        hosted::sensors.gyroX = imu.gx;
        hosted::sensors.gyroY = imu.gy;
        hosted::sensors.yawRate = imu.gz;
        hosted::sensors.yaw = imu.yaw;
        control.gimbal.refresh();
        control.gimbal.setAnglesWithRates(d.yaw, d.pitch, d.yawRate, d.pitchRate);
        ++hosted::timeMs;
        EXPECT_NEAR(control.gimbal.getPitchEncoderValue(), f.pitchEncoder, 6e-4);
        f.pitchEncoder = control.gimbal.getPitchEncoderValue();  // one more quantisation
        sim.tick(f, imu, d);

        const int yaw = yawMotor.getOutputDesired(), pitch = -pitchMotor.getOutputDesired();
        worstYaw = std::max(worstYaw, std::abs(yaw - sim.yawOut));
        worstPitch = std::max(worstPitch, std::abs(pitch - sim.pitchOut));
        largestYaw = std::max(largestYaw, std::abs(yaw));
        largestPitch = std::max(largestPitch, std::abs(pitch));
        ASSERT_NEAR(control.gimbal.getAimPitch(), sim.posePitch, 1e-5);
        plant.step(yaw, pitch, d.chassisRate, d.baseMoment);
    }
    hosted::sensors = {};
    // Rounding of yaw at 2 pi, against commands of thousands of counts.
    EXPECT_LE(worstYaw, 20);
    EXPECT_LE(worstPitch, 2);
    EXPECT_GT(largestYaw, 2000);
    EXPECT_GT(largestPitch, 2000);
}
