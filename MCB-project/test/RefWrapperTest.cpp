// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <sys/socket.h>
#include <unistd.h>
#include <initializer_list>
#include <iterator>
#include <utility>
#include "drivers.hpp"
#include "hosted/clock.hpp"
#include "hosted/uart.hpp"
#include "robots/sentry/SentryHardware.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"
#include "subsystems/ui/objects/AllRobotHealthNumbers.hpp"

namespace {
using RefSerial = tap::communication::serial::RefSerial;
using GameType = RefSerialData::Rx::GameType;
using GameStage = RefSerialData::Rx::GameStage;

class RefWrapperTest : public ::testing::Test {
protected:
    src::Drivers drivers;

    void SetUp() override {
        hosted::timeMs = 5000;
        hosted::sensors = {};
    }

    void send(uint16_t type, uint16_t length, std::initializer_list<std::pair<int, uint8_t>> bytes) {
        RefSerial::ReceivedSerialMessage message{};
        std::fill(std::begin(message.data), std::end(message.data), 0);  // {} leaves it unset
        message.messageType = type;
        message.header.dataLength = length;
        for (const auto& [index, value] : bytes) message.data[index] = value;
        drivers.refSerial.messageReceiveCallback(message);
    }
    void game(GameStage stage, uint8_t secondsLeft) {
        send(RefSerial::REF_MESSAGE_TYPE_GAME_STATUS, 11,
             {{0, static_cast<uint8_t>(static_cast<int>(GameType::ROBOMASTER_RMUL_3V3) |
                                       static_cast<int>(stage) << 4)},
              {1, secondsLeft}});
    }
    void robot(uint8_t id) { send(RefSerial::REF_MESSAGE_TYPE_ROBOT_STATUS, 13, {{0, id}}); }
    void loseReferee() {
        hosted::timeMs += 60000;
        ASSERT_FALSE(drivers.refSerial.getRefSerialReceivingData());
    }
};

TEST_F(RefWrapperTest, BlueRobotStaysBlueWhenTheRefereeLinkDrops) {
    EXPECT_FALSE(drivers.refWrapper.isBlue());
    robot(107);
    EXPECT_TRUE(drivers.refWrapper.isBlue());
    loseReferee();
    EXPECT_EQ(drivers.refWrapper.getRedTeamId(), 7);
    EXPECT_TRUE(drivers.refWrapper.isBlue());
}

TEST_F(RefWrapperTest, RedRobotIsNotBlue) {
    robot(7);
    EXPECT_FALSE(drivers.refWrapper.isBlue());
}

// Flywheel stop buttons work again once the link is gone.
TEST_F(RefWrapperTest, InGameNeedsALiveRefereeLink) {
    EXPECT_FALSE(drivers.refWrapper.inGame());
    game(GameStage::IN_GAME, 200);
    EXPECT_TRUE(drivers.refWrapper.inGame());
    loseReferee();
    EXPECT_FALSE(drivers.refWrapper.inGame());
}

// waypoint_nav starts its route on IN_GAME, so only the referee may say it.
TEST_F(RefWrapperTest, StageAndTimeMatchTheReferee) {
    for (const auto stage : {GameStage::PREMATCH, GameStage::SETUP, GameStage::INITIALIZATION,
                             GameStage::COUNTDOWN, GameStage::IN_GAME, GameStage::END_GAME}) {
        for (const uint8_t seconds : {0, 1, 5}) {
            game(stage, seconds);
            EXPECT_EQ(drivers.refWrapper.getGameStage(), stage);
            EXPECT_EQ(drivers.refWrapper.getStageTime(), seconds);
        }
    }
}

TEST_F(RefWrapperTest, JetsonSeesACountdownAtZeroAsACountdown) {
    int sockets[2];
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, sockets), 0);
    hosted::setJetsonFd(sockets[0]);
    robots::SentryHardware hardware{&drivers};
    subsystems::GimbalSubsystem gimbal{&drivers, &hardware.yawMotor, &hardware.pitchMotor};
    subsystems::JetsonSubsystem jetson{&drivers, &gimbal, nullptr};
    int frames = 0;
    for (int i = 0; i < 400; ++i, ++hosted::timeMs) {
        game(GameStage::COUNTDOWN, 0);
        jetson.refresh();
        uint8_t bytes[256];
        const ssize_t n = read(sockets[1], bytes, sizeof(bytes));
        if (n < 10 || bytes[5] != subsystems::REF_SYS) continue;
        ++frames;
        EXPECT_EQ(bytes[7], static_cast<uint8_t>(GameStage::COUNTDOWN));
        EXPECT_EQ(bytes[8] | bytes[9] << 8, 0);
    }
    EXPECT_GT(frames, 0);
    hosted::setJetsonFd(-1);
    close(sockets[0]);
    close(sockets[1]);
}

// A referee system without a match server never sends a game type.
TEST_F(RefWrapperTest, UiDrawsWithoutAGameType) {
    subsystems::UISubsystem ui{&drivers};
    StringGraphic text{subsystems::UISubsystem::Color::CYAN, "ui", 10, 10, 20, 2};
    GraphicsContainer container;
    container.addGraphicsObject(&text);
    ui.setTopLevelContainer(&container);
    const auto run = [&](bool referee) {
        for (int i = 0; i < 2000; ++i, ++hosted::timeMs) {
            if (referee) robot(7);
            ui.refresh();
        }
    };
    run(false);
    EXPECT_EQ(container.countNeedRedrawn(), 1);
    run(true);
    ASSERT_EQ(drivers.refSerial.getGameData().gameType, GameType::UNKNOWN);
    EXPECT_EQ(container.countNeedRedrawn(), 0);
}

TEST_F(RefWrapperTest, HealthNumbersDrawOnlyTheSixRobots) {
    AllRobotHealthNumbers numbers{&drivers};
    EXPECT_EQ(numbers.size(), 6);
}
}  // namespace
