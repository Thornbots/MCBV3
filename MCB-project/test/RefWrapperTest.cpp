// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <initializer_list>
#include <iterator>
#include <utility>
#include "drivers.hpp"
#include "hosted/clock.hpp"

namespace {
using RefSerial = tap::communication::serial::RefSerial;
using GameType = RefSerialData::Rx::GameType;
using GameStage = RefSerialData::Rx::GameStage;

class RefWrapperTest : public ::testing::Test {
protected:
    src::Drivers drivers;

    void SetUp() override { hosted::timeMs = 5000; }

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

TEST_F(RefWrapperTest, CountdownAtZeroCountsAsInGame) {
    game(GameStage::COUNTDOWN, 1);
    EXPECT_EQ(drivers.refWrapper.getGameStage(), GameStage::COUNTDOWN);
    game(GameStage::COUNTDOWN, 0);
    EXPECT_EQ(drivers.refWrapper.getGameStage(), GameStage::IN_GAME);
    EXPECT_EQ(drivers.refWrapper.getStageTime(), 300);
}
}  // namespace
