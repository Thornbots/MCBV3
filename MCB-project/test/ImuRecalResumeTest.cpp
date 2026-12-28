// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// tools/test_hosted_cpp.sh builds and runs this once per robot.
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>
#include "hosted/clock.hpp"
#include "hosted/uart.hpp"
#include "robots/RobotControl.hpp"

namespace {
class ImuRecalResumeTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    RobotControl control{&drivers};
    int sockets[2] = {-1, -1};

    void SetUp() override {
        hosted::timeMs = 0;
        hosted::sensors = {};
        ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets), 0);
        hosted::setJetsonFd(sockets[0]);
        drivers.remote.initialize();
        control.initialize();
        tick();  // main boots with the controller off
        connect();
        tick();
        ASSERT_TRUE(scheduled(control.noSpinDriveCommand));
        ASSERT_TRUE(scheduled(control.lookJoystickOffset));
    }
    void TearDown() override {
        close(sockets[0]);
        close(sockets[1]);
        hosted::setJetsonFd(-1);
        hosted::sensors = {};
    }

    // Centred sticks, right switch middle (controller drive), left switch down (offset look).
    void connect() {
        uint64_t bits = 0;
        for (int i = 0; i < 4; ++i) bits |= uint64_t{1024} << (11 * i);
        bits |= uint64_t{0xB} << 44;
        uint8_t remote[18]{};
        for (int i = 0; i < 6; ++i) remote[i] = bits >> (8 * i);
        remote[17] = 4;
        hosted::queueUart(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
        drivers.remote.read();
        ASSERT_TRUE(drivers.remote.isConnected());
    }
    void tick() {
        drivers.commandScheduler.run();
        control.update();
        ++hosted::timeMs;
    }
    void recalibrate() {
        control.stopForImuRecal();
        for (int i = 0; i < 10; ++i) tick();
        EXPECT_FALSE(scheduled(control.drivetrainFollowJoystick));
        EXPECT_FALSE(scheduled(control.drivetrainFollowKeyboard));
        control.resumeAfterImuRecal();
        tick();
    }
    bool scheduled(tap::control::Command& command) {
        return drivers.commandScheduler.isCommandScheduled(&command);
    }
};
}

TEST_F(ImuRecalResumeTest, ControllerDriverKeepsControllerDriveAndLook) {
    recalibrate();
    EXPECT_TRUE(scheduled(control.drivetrainFollowJoystick));
    EXPECT_FALSE(scheduled(control.drivetrainFollowKeyboard));
    EXPECT_TRUE(control.drivetrain.isInControllerMode);
    EXPECT_TRUE(scheduled(control.lookJoystickOffset));
}

TEST_F(ImuRecalResumeTest, KeyboardDriverKeepsKeyboardDrive) {
    drivers.commandScheduler.addCommand(&control.drivetrainFollowKeyboard);
    tick();
    recalibrate();
    EXPECT_TRUE(scheduled(control.drivetrainFollowKeyboard));
    EXPECT_FALSE(scheduled(control.drivetrainFollowJoystick));
    EXPECT_TRUE(control.drivetrain.isInKeyboardMode);
}
