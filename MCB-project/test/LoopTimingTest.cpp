// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>
#include <vector>
#include "hosted/clock.hpp"
#include "hosted/sensors.hpp"
#include "hosted/uart.hpp"
#include "robots/RobotControl.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"

namespace {

double threadCpuMicroseconds() {
    struct timespec ts {};
    EXPECT_EQ(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts), 0);
    return static_cast<double>(ts.tv_sec) * 1e6 + static_cast<double>(ts.tv_nsec) * 1e-3;
}

void feedMotorFeedback(tap::motor::DjiMotor& motor, const uint8_t data[8]) {
    modm::can::Message msg(motor.getMotorIdentifier(), 8);
    for (int i = 0; i < 8; ++i) {
        msg.data[i] = data[i];
    }
    motor.processMessage(msg);
}

class LoopTimingTest : public ::testing::Test {
protected:
    std::unique_ptr<src::Drivers> drivers;
    std::unique_ptr<robots::SentryControl> control;
    int sockets[2] = {-1, -1};

    void SetUp() override {
        hosted::timeMs = 0;
        hosted::sensors = {};
        ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets), 0);
        hosted::setJetsonFd(sockets[0]);

        drivers = std::make_unique<src::Drivers>();
        control = std::make_unique<robots::SentryControl>(drivers.get());
        drivers->can.initialize();
        drivers->remote.initialize();
        drivers->refSerial.initialize();
        drivers->uart.initialize();
        drivers->recal.setIsFirstCalibrating();
        drivers->recal.setIsDoneCalibrating();
        control->initialize();

        // Put referee into IN_GAME with an active sentry robot status.
        tap::communication::serial::RefSerial::ReceivedSerialMessage game{};
        std::fill(std::begin(game.data), std::end(game.data), 0);
        game.messageType = tap::communication::serial::RefSerial::REF_MESSAGE_TYPE_GAME_STATUS;
        game.header.dataLength = 11;
        game.data[0] = static_cast<uint8_t>(RefSerialData::Rx::GameStage::IN_GAME) << 4;
        drivers->refSerial.messageReceiveCallback(game);

        tap::communication::serial::RefSerial::ReceivedSerialMessage robot{};
        std::fill(std::begin(robot.data), std::end(robot.data), 0);
        robot.messageType = tap::communication::serial::RefSerial::REF_MESSAGE_TYPE_ROBOT_STATUS;
        robot.header.dataLength = 13;
        robot.data[0] = 7;  // red sentry
        robot.data[2] = 100;
        robot.data[4] = 100;
        drivers->refSerial.messageReceiveCallback(robot);
    }

    void TearDown() override {
        hosted::setJetsonFd(-1);
        for (int fd : sockets) {
            if (fd >= 0) close(fd);
        }
        control.reset();
        drivers.reset();
        hosted::sensors = {};
    }

    void sendNavGoal(float x, float y) {
        communication::UARTCommunication::ReceivedSerialMessage msg{};
        const subsystems::NavGoal goal{x, y};
        msg.messageType = subsystems::NAV_GOAL;
        msg.header.dataLength = sizeof(goal);
        std::memcpy(msg.data, &goal, sizeof(goal));
        drivers->uart.messageReceiveCallback(msg);
    }

    void sendTargetState(float yaw) {
        subsystems::TargetState target{};
        target.center[0] = 3.0f;
        target.center[1] = 0.2f;
        target.center[2] = 0.3f;
        target.velocity[0] = 0.3f;
        target.velocity[1] = 2.0f;
        target.velocity[2] = 0.0f;
        target.acceleration[0] = 0.2f;
        target.acceleration[1] = -0.4f;
        target.acceleration[2] = 0.0f;
        target.yaw = yaw;
        target.yaw_rate = 9.0f;
        target.radius[0] = 0.25f;
        target.radius[1] = 0.20f;
        target.z_offset[0] = 0.05f;
        target.z_offset[1] = -0.05f;
        target.state_age_ms = 5;
        target.detection_age_ms = 8;
        target.track_id = 1;
        target.confidence = 255;
        target.flags = subsystems::TARGET_STATE_FLAG_VALID;

        communication::UARTCommunication::ReceivedSerialMessage msg{};
        msg.messageType = subsystems::TARGET_STATE;
        msg.header.dataLength = sizeof(target);
        std::memcpy(msg.data, &target, sizeof(target));
        drivers->uart.messageReceiveCallback(msg);
    }

    void drainJetsonSocket() {
        uint8_t buf[512];
        while (recv(sockets[1], buf, sizeof(buf), MSG_DONTWAIT) > 0) {
        }
    }
};

TEST_F(LoopTimingTest, Every1kHzCycleCompletesWithinOneMillisecond) {
    // DBUS remote frame selecting auto-drive (right switch up) and auto-fire (left switch up).
    const uint8_t switches = 8 | (1 << 4) | (1 << 6);
    const uint8_t remote[18] = {0, 4, 32, 0, 1, switches, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4};
    const uint8_t motorFeedback[8] = {0x10, 0x00, 0x01, 0x00, 0x00, 0x10, 30, 0};

    constexpr int kNumCycles = 1000;
    std::vector<double> cycleUs;
    cycleUs.reserve(kNumCycles);

    // Connect the controller before the timed loop so auto-drive and auto-fire triggers are active.
    hosted::queueUart(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
    drivers->remote.read();
    ASSERT_TRUE(drivers->remote.isConnected());

    sendNavGoal(2.5f, -1.5f);
    sendTargetState(0.0f);

    for (int cycle = 0; cycle < kNumCycles; ++cycle) {
        if (cycle % 10 == 0) {
            sendTargetState(std::fmod(cycle * 0.009f, 6.2831853f) - 3.1415926f);
        }
        if (cycle % 50 == 0) {
            sendNavGoal(2.5f, -1.5f);
        }
        hosted::queueUart(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
        hosted::sensors.podX = 0.001f * cycle;
        hosted::sensors.podY = -0.0005f * cycle;
        hosted::sensors.podVx = 0.5f;
        hosted::sensors.podVy = -0.25f;
        hosted::sensors.yaw = 0.001f * cycle;
        hosted::sensors.yawRate = 0.5f;

        const double startUs = threadCpuMicroseconds();

        drivers->remote.read();
        for (int poll = 0; poll < 200; ++poll) {
            drivers->refSerial.updateSerial();
            drivers->uart.updateSerial();
        }
        auto& h = control->hardware;
        for (auto* motor : {&h.yawMotor, &h.pitchMotor, &h.indexMotor, &h.odoMotor,
                            &h.flywheelMotor1, &h.flywheelMotor2, &h.driveMotor1,
                            &h.driveMotor2, &h.driveMotor3, &h.driveMotor4}) {
            feedMotorFeedback(*motor, motorFeedback);
        }
        control->updateMapping();
        drivers->commandScheduler.run();
        drivers->hitTracker.update();
        control->update();
        drivers->djiMotorTxHandler.encodeAndSendCanData();

        const double elapsedUs = threadCpuMicroseconds() - startUs;
        cycleUs.push_back(elapsedUs);

        ++hosted::timeMs;
        drainJetsonSocket();
    }

    ASSERT_TRUE(drivers->remote.isConnected());
    EXPECT_TRUE(drivers->commandScheduler.isCommandScheduled(&control->autoDrive));
    EXPECT_TRUE(drivers->commandScheduler.isCommandScheduled(&control->autoFire));

    std::vector<double> sorted = cycleUs;
    std::sort(sorted.begin(), sorted.end());
    double sumUs = 0.0;
    for (double v : sorted) {
        sumUs += v;
    }
    const double meanUs = sumUs / sorted.size();
    const double p99Us = sorted[sorted.size() * 99 / 100];
    const double maxUs = sorted.back();
    std::printf("[LoopTiming] cycles=%d mean_us=%.3f p99_us=%.3f max_us=%.3f\n",
                kNumCycles, meanUs, p99Us, maxUs);

    EXPECT_LT(maxUs, 1000.0) << "1kHz cycle budget (1000 us) exceeded: mean="
                              << meanUs << " us, p99=" << p99Us
                              << " us, max=" << maxUs << " us";
}

}  // namespace
