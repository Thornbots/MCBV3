// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// Hero and standard have no absolute yaw sensor (MCBV3 #189). tools/test_hosted_cpp.sh
// builds this once per robot; the sentry re-reads its encoder instead.
#include <gtest/gtest.h>
#ifndef SENTRY
#include <sys/socket.h>
#include <unistd.h>
#include <cmath>
#include <vector>
#include "hosted/clock.hpp"
#include "hosted/uart.hpp"
#include "robots/RobotControl.hpp"

namespace {
constexpr float DEG = PI / 180;
constexpr float ROTOR_TURN = 2 * PI / YAW_TOTAL_RATIO;  // 8.3 degrees of head

class YawZeroTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    RobotControl control{&drivers};
    bool remoteOn = false, motorOn = true;
    float head = 0;  // the head's true angle from straight ahead; the chassis stays still
    std::vector<int16_t> yawOutput;
    int sockets[2] = {-1, -1};

    void SetUp() override {
        hosted::timeMs = 1;
        hosted::sensors = {};
        ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets), 0);
        hosted::setJetsonFd(sockets[0]);
        drivers.remote.initialize();
        control.initialize();
    }
    void TearDown() override {
        close(sockets[0]);
        close(sockets[1]);
        hosted::setJetsonFd(-1);
        hosted::sensors = {};
    }

    // Right switch middle (controller drive, no spin), left switch middle (stick look).
    void sendRemote(float forward, float turn) {
        const uint64_t channels[4] = {1024 + static_cast<uint64_t>(660 * turn), 1024, 1024, 1024 + static_cast<uint64_t>(660 * forward)};
        uint64_t bits = 0;
        for (int i = 0; i < 4; ++i) bits |= channels[i] << (11 * i);
        bits |= uint64_t{0xF} << 44;
        uint8_t remote[18]{};
        for (int i = 0; i < 6; ++i) remote[i] = bits >> (8 * i);
        remote[17] = 4;
        // A disconnected Remote empties its port on every read, so the first packet comes after that.
        const auto queue = hosted::timeMs > 100 && !drivers.remote.isConnected() ? hosted::queueUartAfterDiscard : hosted::queueUart;
        queue(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
    }
    void sendYawFeedback() {
        const float turns = head / ROTOR_TURN;
        const auto ticks = static_cast<uint16_t>(std::lround((turns - std::floor(turns)) * 8192)) % 8192;
        modm::can::Message feedback(control.hardware.yawMotor.getMotorIdentifier(), 8);
        for (auto& byte : feedback.data) byte = 0;
        feedback.data[0] = ticks >> 8;
        feedback.data[1] = ticks & 0xff;
        control.hardware.yawMotor.processMessage(feedback);
    }
    void run(int ms, float forward = 0, float turn = 0) {
        for (int i = 0; i < ms; ++i) {
            if (remoteOn && hosted::timeMs % 10 == 0) sendRemote(forward, turn);
            drivers.remote.read();
            if (motorOn) sendYawFeedback();
            hosted::sensors.yaw = head;
            drivers.commandScheduler.run();
            control.update();
            yawOutput.push_back(control.hardware.yawMotor.getOutputDesired());
            ++hosted::timeMs;
        }
    }
    void turnHeadTo(float target) {
        const float step = std::copysign(DEG, target - head);
        while (std::abs(target - head) > DEG) {
            head += step;
            run(1);
        }
        head = target;
        run(20);
    }
    float yaw() { return control.gimbal.getYawEncoderValue(); }
    void remoteDropout() {
        remoteOn = false;
        run(300);
        ASSERT_FALSE(drivers.remote.isConnected());
        remoteOn = true;
        run(30);
        ASSERT_TRUE(drivers.remote.isConnected());
    }
    void bootStraightAhead() {
        run(50);
        remoteOn = true;
        run(30);
        ASSERT_NEAR(yaw(), 0, 1e-3f);
    }
};

TEST_F(YawZeroTest, RemoteDropoutKeepsTheHeadAngle) {
    bootStraightAhead();
    turnHeadTo(90 * DEG);
    ASSERT_NEAR(yaw(), 90 * DEG, 2e-3f);
    remoteDropout();
    EXPECT_NEAR(yaw(), 90 * DEG, 2e-3f);

    // The motor still reports while the remote is off, so a hand-turned head is followed too.
    remoteOn = false;
    run(300);
    turnHeadTo(-40 * DEG);
    remoteOn = true;
    run(30);
    EXPECT_NEAR(yaw(), -40 * DEG, 2e-3f);
}

TEST_F(YawZeroTest, YawMotorDropoutKeepsTheHeadAngle) {
    bootStraightAhead();
    turnHeadTo(90 * DEG);
    motorOn = false;
    run(300);
    ASSERT_FALSE(control.gimbal.isYawMotorOnline());
    head += 0.4f * ROTOR_TURN;
    motorOn = true;
    run(30);
    EXPECT_NEAR(yaw(), head, 2e-3f);

    // The known limit: turned further than half a rotor turn while the motor was silent, the
    // angle is off by whole rotor turns, never by the head's full angle.
    motorOn = false;
    run(300);
    head += 0.9f * ROTOR_TURN;
    motorOn = true;
    run(30);
    EXPECT_NEAR(yaw(), head - ROTOR_TURN, 2e-3f);
}

TEST_F(YawZeroTest, DriveDirectionSurvivesADropout) {
    bootStraightAhead();
    turnHeadTo(90 * DEG);
    run(50, 1.0f);
    const Pose2d before = control.drivetrain.getHostedTargetVelocity();
    ASSERT_GT(before.magnitude(), 0.5f);
    remoteDropout();
    run(50, 1.0f);
    const Pose2d after = control.drivetrain.getHostedTargetVelocity();
    EXPECT_NEAR(after.getX(), before.getX(), 0.02f);
    EXPECT_NEAR(after.getY(), before.getY(), 0.02f);
}

// Before the first drive the head may be straightened by hand; that is still where zero is.
TEST_F(YawZeroTest, ZeroIsWhereTheHeadPointsWhenFirstReady) {
    head = 60 * DEG;
    run(50);
    turnHeadTo(0);
    remoteOn = true;
    run(30);
    EXPECT_NEAR(yaw(), 0, 1e-3f);
}

TEST_F(YawZeroTest, ZeroIsWhereTheHeadPointsWhenTheMotorPowersUpLast) {
    motorOn = false;
    head = 0.7f * ROTOR_TURN;
    remoteOn = true;
    run(200);
    motorOn = true;
    run(30);
    EXPECT_NEAR(yaw(), 0, 1e-3f);
}

// The head is held on the IMU, so neither zeroing nor keeping the encoder may move it.
TEST_F(YawZeroTest, HeadIsNeverDrivenByPowerOnOrReconnect) {
    std::vector<int16_t> stickOutput[2];
    for (int turned = 0; turned < 2; ++turned) {
        SCOPED_TRACE(turned ? "head turned 90 degrees" : "head straight");
        yawOutput.clear();
        run(50);
        remoteOn = true;
        run(100);  // the first pass is power-on
        remoteOn = false;
        run(300);
        if (turned) turnHeadTo(90 * DEG);
        remoteOn = true;
        run(100);
        motorOn = false;
        run(300);
        motorOn = true;
        run(100);
        for (size_t i = 0; i < yawOutput.size(); ++i) ASSERT_EQ(yawOutput[i], 0) << "ms " << i;

        // Stick yaw gives the same motor command whatever the encoder reads. Start both
        // passes at the same point between remote packets.
        while (hosted::timeMs % 10 != 0) run(1);
        yawOutput.clear();
        run(100, 0, 0.5f);
        stickOutput[turned] = yawOutput;
        EXPECT_GT(std::abs(yawOutput.back()), 100);
        remoteOn = false;
        run(300);
        head = 0;
    }
    ASSERT_EQ(stickOutput[0].size(), stickOutput[1].size());
    for (size_t i = 0; i < stickOutput[0].size(); ++i) EXPECT_NEAR(stickOutput[0][i], stickOutput[1][i], 2) << "ms " << i;
}
}  // namespace
#endif
