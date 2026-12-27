// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <cstdlib>
#include <initializer_list>
#include <iterator>
#include <utility>
#include "hosted/clock.hpp"
#include "robots/sentry/SentryHardware.hpp"
#include "subsystems/drivetrain/DrivetrainDriveCommand.hpp"

namespace {
using RefSerial = tap::communication::serial::RefSerial;
using GameType = RefSerialData::Rx::GameType;
using GameStage = RefSerialData::Rx::GameStage;

constexpr GameStage STAGES[] = {GameStage::PREMATCH, GameStage::SETUP, GameStage::INITIALIZATION,
                                GameStage::COUNTDOWN, GameStage::IN_GAME, GameStage::END_GAME};

class DrivetrainPowerLimitTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    robots::SentryHardware hardware{&drivers};
    subsystems::DrivetrainSubsystem drive{&drivers, &hardware.driveMotor1,
        &hardware.driveMotor2, &hardware.driveMotor3, &hardware.driveMotor4};
    subsystems::GimbalSubsystem gimbal{&drivers, &hardware.yawMotor, &hardware.pitchMotor};

    void SetUp() override {
        hosted::timeMs = 5000;
        hosted::sensors = {};
    }
    void TearDown() override { hosted::sensors = {}; }

    void send(uint16_t type, uint16_t length, std::initializer_list<std::pair<int, uint8_t>> bytes) {
        RefSerial::ReceivedSerialMessage message{};
        std::fill(std::begin(message.data), std::end(message.data), 0);  // {} leaves it unset
        message.messageType = type;
        message.header.dataLength = length;
        for (const auto& [index, value] : bytes) message.data[index] = value;
        drivers.refSerial.messageReceiveCallback(message);
    }
    void game(int type, GameStage stage) {
        send(RefSerial::REF_MESSAGE_TYPE_GAME_STATUS, 11,
             {{0, static_cast<uint8_t>(type | static_cast<int>(stage) << 4)}});
    }
    void robotLimit(uint8_t watts) {
        send(RefSerial::REF_MESSAGE_TYPE_ROBOT_STATUS, 13, {{0, 7}, {10, watts}});
    }
    void buffer(uint8_t joules) {
        send(RefSerial::REF_MESSAGE_TYPE_POWER_AND_HEAT, 16, {{8, joules}});
    }
    void feedback(tap::motor::DjiMotor& motor, int16_t rpm) {
        modm::can::Message message(motor.getMotorIdentifier(), 8);
        std::fill(std::begin(message.data), std::end(message.data), 0);
        message.data[2] = static_cast<uint16_t>(rpm) >> 8;
        message.data[3] = static_cast<uint16_t>(rpm) & 0xff;
        motor.processMessage(message);
    }
    float limit() {
        drive.refresh();
        return drive.powerLimit;
    }
    int largestOutput() {
        int largest = 0;
        for (const auto* motor : {&hardware.driveMotor1, &hardware.driveMotor2,
                &hardware.driveMotor3, &hardware.driveMotor4})
            largest = std::max(largest, std::abs(static_cast<int>(motor->getOutputDesired())));
        return largest;
    }
};

TEST_F(DrivetrainPowerLimitTest, ThreeVThreeStartupIsCappedAt80W) {
    for (const uint8_t live : {80, 100, 120, 240}) {
        for (const auto stage : STAGES) {
            game(static_cast<int>(GameType::ROBOMASTER_RMUL_3V3), stage);
            robotLimit(live);
            const bool startup = stage == GameStage::INITIALIZATION || stage == GameStage::COUNTDOWN;
            EXPECT_FLOAT_EQ(limit(), startup ? 80 : live) << "stage " << static_cast<int>(stage);
        }
    }
}

TEST_F(DrivetrainPowerLimitTest, ALowerRefereeLimitWinsDuringStartup) {
    game(static_cast<int>(GameType::ROBOMASTER_RMUL_3V3), GameStage::COUNTDOWN);
    robotLimit(45);
    EXPECT_FLOAT_EQ(limit(), 45);
}

// Every other value of the 4-bit field, since the Sentry Tournament's is unpublished.
TEST_F(DrivetrainPowerLimitTest, OtherGameTypesFollowTheRefereeAtEveryStage) {
    for (int type = 0; type < 16; ++type) {
        if (type == static_cast<int>(GameType::ROBOMASTER_RMUL_3V3)) continue;
        for (const auto stage : STAGES) {
            for (const uint8_t live : {80, 120}) {
                game(type, stage);
                robotLimit(live);
                EXPECT_FLOAT_EQ(limit(), live) << "type " << type << " stage " << static_cast<int>(stage);
            }
        }
    }
}

TEST_F(DrivetrainPowerLimitTest, NoRefereeDataUses80W) { EXPECT_FLOAT_EQ(limit(), 80); }

TEST_F(DrivetrainPowerLimitTest, GameStatusWithoutRobotStatusUses80W) {
    for (int type = 0; type < 16; ++type) {
        for (const auto stage : STAGES) {
            game(type, stage);
            EXPECT_FLOAT_EQ(limit(), 80);
        }
    }
}

TEST_F(DrivetrainPowerLimitTest, ZeroRefereeLimitUses80W) {
    game(static_cast<int>(GameType::UNKNOWN), GameStage::IN_GAME);
    robotLimit(120);
    EXPECT_FLOAT_EQ(limit(), 120);
    robotLimit(0);
    EXPECT_FLOAT_EQ(limit(), 80);
}

TEST_F(DrivetrainPowerLimitTest, LostRefereeCapsTheLastLimitUntilItReturns) {
    game(static_cast<int>(GameType::UNKNOWN), GameStage::IN_GAME);
    robotLimit(120);
    hosted::timeMs += 999;
    EXPECT_FLOAT_EQ(limit(), 120);
    hosted::timeMs += 1;
    EXPECT_FLOAT_EQ(limit(), 80);
    robotLimit(120);
    EXPECT_FLOAT_EQ(limit(), 120);
    robotLimit(45);
    hosted::timeMs += 5000;
    EXPECT_FLOAT_EQ(limit(), 45);
}

TEST_F(DrivetrainPowerLimitTest, StaleRobotStatusIsCappedWhileOtherMessagesArrive) {
    robotLimit(120);
    for (int i = 0; i < 10; ++i) {
        hosted::timeMs += 100;
        game(static_cast<int>(GameType::UNKNOWN), GameStage::IN_GAME);
    }
    ASSERT_TRUE(drivers.refSerial.getRefSerialReceivingData());
    EXPECT_FLOAT_EQ(limit(), 80);
}

// The buffer reads 0 J too, so 10 W more comes off.
TEST_F(DrivetrainPowerLimitTest, MissingRefereeStillLimitsTorqueFromRest) {
    drive.refresh();
    drive.setTargetTranslation(Pose2d(5, 0, 0), false);
    const int missing = largestOutput();
    drive.powerLimit = 0;
    drive.setTargetTranslation(Pose2d(5, 0, 0), false);
    RecordProperty("missing_output", missing);
    RecordProperty("zero_watt_output", largestOutput());
    EXPECT_GT(missing, 0);
    EXPECT_LT(missing, largestOutput());
}

// The sentry spins at -12 rad/s, below autoboost's 6 rad/s threshold, so 80 W still boosts.
TEST_F(DrivetrainPowerLimitTest, BeybladeBoostsAt80WOnlyWithBufferToSpend) {
    feedback(hardware.yawMotor, 0);
    // About -8 rad/s of chassis spin: fast enough for power, not torque, to be the limit.
    for (auto* motor : {&hardware.driveMotor1, &hardware.driveMotor2,
            &hardware.driveMotor3, &hardware.driveMotor4}) feedback(*motor, 5400);
    ASSERT_TRUE(gimbal.isYawMotorOnline());
    game(static_cast<int>(GameType::ROBOMASTER_RMUL_3V3), GameStage::IN_GAME);
    robotLimit(80);
    // A new drivetrain each time, so no sample inherits the last one's state.
    const auto output = [&](uint8_t joules) {
        buffer(joules);
        subsystems::DrivetrainSubsystem fresh{&drivers, &hardware.driveMotor1,
            &hardware.driveMotor2, &hardware.driveMotor3, &hardware.driveMotor4};
        fresh.linearVelocityMultiplierTimes100 = 0;
        commands::DrivetrainDriveCommand spin(&drivers, &fresh, &gimbal,
            commands::DriveMode::BEYBLADE, commands::ControlMode::CONTROLLER);
        spin.initialize();
        fresh.refresh();
        EXPECT_FLOAT_EQ(fresh.powerLimit, 80);
        fresh.angularVel = -12;
        spin.execute();
        return largestOutput();
    };
    const int full = output(60), above = output(31), at = output(30), low = output(15);
    RecordProperty("boosted_output", above);
    RecordProperty("unboosted_output", at);
    RecordProperty("throttled_output", low);
    EXPECT_EQ(full, above);
    EXPECT_GT(above, at);
    EXPECT_GT(at, low);
}
}  // namespace
