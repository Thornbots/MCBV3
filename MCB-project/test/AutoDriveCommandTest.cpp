// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <iterator>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>
#include "subsystems/jetson/AutoDriveCommand.hpp"
#include "subsystems/odometry/I2cOdometry.hpp"
#include "subsystems/drivetrain/DrivetrainDriveCommand.hpp"
#include "hosted/clock.hpp"
#include "hosted/uart.hpp"
#include "robots/sentry/SentryHardware.hpp"

namespace commands {
class AutoDriveCommandTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    robots::SentryHardware hardware{&drivers};
    subsystems::DrivetrainSubsystem drive{&drivers, &hardware.driveMotor1,
        &hardware.driveMotor2, &hardware.driveMotor3, &hardware.driveMotor4};
    subsystems::GimbalSubsystem gimbal{&drivers, &hardware.yawMotor, &hardware.pitchMotor};
    subsystems::I2cOdometry pods{&drivers, &hardware.odoMotor};
    subsystems::OdometrySubsystem odo{&drivers, &pods, &gimbal};

    void SetUp() override {
        hosted::timeMs = 0;
        hosted::sensors = {};
        drivers.remote.initialize();
        const uint8_t remote[18] = {0, 4, 32, 0, 1, 88, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4};
        hosted::queueUart(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
        drivers.remote.read();
        ASSERT_TRUE(drivers.remote.isConnected());
        tap::communication::serial::RefSerial::ReceivedSerialMessage game{};
        std::fill(std::begin(game.data), std::end(game.data), 0);
        game.messageType = tap::communication::serial::RefSerial::REF_MESSAGE_TYPE_GAME_STATUS;
        game.header.dataLength = 11;
        game.data[0] = static_cast<uint8_t>(RefSerialData::Rx::GameStage::IN_GAME) << 4;
        drivers.refSerial.messageReceiveCallback(game);
    }

    void TearDown() override { hosted::sensors = {}; }

    void team(bool blue, bool returning = false) {
        tap::communication::serial::RefSerial::ReceivedSerialMessage robot{};
        std::fill(std::begin(robot.data), std::end(robot.data), 0);
        robot.messageType = tap::communication::serial::RefSerial::REF_MESSAGE_TYPE_ROBOT_STATUS;
        robot.header.dataLength = 13;
        robot.data[0] = blue ? 107 : 7;  // sentry IDs
        robot.data[2] = returning ? 50 : 100;
        robot.data[4] = 100;
        drivers.refSerial.messageReceiveCallback(robot);
        odo.refresh();
        ASSERT_EQ(drivers.refSerial.getRobotData().currentHp, returning ? 50 : 100);
        ASSERT_EQ(drivers.refSerial.getRobotData().maxHp, 100);
    }

    void goal(float x, float y) {
        communication::UARTCommunication::ReceivedSerialMessage message{};
        const subsystems::NavGoal goal{x, y};
        message.messageType = subsystems::NAV_GOAL;
        message.header.dataLength = sizeof(goal);
        std::memcpy(message.data, &goal, sizeof(goal));
        drivers.uart.messageReceiveCallback(message);
    }

    void stage(RefSerialData::Rx::GameStage gameStage) {
        tap::communication::serial::RefSerial::ReceivedSerialMessage game{};
        std::fill(std::begin(game.data), std::end(game.data), 0);
        game.messageType = tap::communication::serial::RefSerial::REF_MESSAGE_TYPE_GAME_STATUS;
        game.header.dataLength = 11;
        game.data[0] = static_cast<uint8_t>(RefSerialData::Rx::GameType::ROBOMASTER_RMUL_3V3) |
                       static_cast<uint8_t>(gameStage) << 4;
        drivers.refSerial.messageReceiveCallback(game);
    }

    float spin() const { return drive.getHostedTargetVelocity().getRotation(); }
    float translation() const { return drive.getHostedTargetVelocity().magnitude(); }

    void chassisYaw(float yaw, float rate) {
        hosted::sensors.yaw = yaw;
        hosted::sensors.yawRate = rate;
        gimbal.refresh();
        gimbal.clearBuildup();
    }

    std::vector<Pose2d> driveWithGoalGap(AutoDriveCommand& command, uint32_t silentFrom,
                                         uint32_t resumeAt, uint32_t end);

    void yawMotorFeedback(uint16_t rotorTicks) {
        modm::can::Message feedback(hardware.yawMotor.getMotorIdentifier(), 8);
        std::fill(std::begin(feedback.data), std::end(feedback.data), 0);
        feedback.data[0] = rotorTicks >> 8;
        feedback.data[1] = rotorTicks & 0xff;
        hardware.yawMotor.processMessage(feedback);
        gimbal.refresh();
        ++hosted::timeMs;
    }
};

TEST_F(AutoDriveCommandTest, RawStartsAtZeroForBothTeamsAndNeverReanchors) {
    for (bool blue : {false, true}) {
        team(blue);
        EXPECT_FLOAT_EQ(odo.getAimX(), 0);
        EXPECT_FLOAT_EQ(odo.getAimY(), 0);
        EXPECT_FALSE(odo.isNavigationLocalized());
    }
    hosted::sensors.podY = 0.5f;
    const float x = odo.getAimX();
    const float y = odo.getAimY();
    EXPECT_NEAR(x, 0, 1e-6f);
    EXPECT_NEAR(y, 0.5f, 1e-6f);
    odo.relocalizeTo(2, 3);
    team(false);
    EXPECT_FLOAT_EQ(odo.getAimX(), x);
    EXPECT_FLOAT_EQ(odo.getAimY(), y);
    EXPECT_FLOAT_EQ(odo.getX(), 2);
    EXPECT_FLOAT_EQ(odo.getY(), 3);
    EXPECT_TRUE(odo.isNavigationLocalized());
    hosted::sensors.podY = 0.75f;
    EXPECT_NEAR(odo.getAimX(), x, 1e-6f);
    EXPECT_NEAR(odo.getAimY(), y + 0.25f, 1e-6f);
}


TEST_F(AutoDriveCommandTest, BothTeamsKeepBootHeadingPodAxesAndVelocity) {
    for (bool blue : {false, true}) {
        team(blue);
        EXPECT_NEAR(odo.getStartYaw(), 1.5707963267948966f, 1e-7f);
        hosted::sensors.podX = 0.3f;
        hosted::sensors.podY = 0.5f;
        hosted::sensors.podVx = -0.2f;
        hosted::sensors.podVy = 0.4f;
        EXPECT_NEAR(odo.getAimX(), 0.3f, 1e-6f);
        EXPECT_NEAR(odo.getAimY(), 0.5f, 1e-6f);
        EXPECT_NEAR(odo.getXVel(), -0.2f, 1e-6f);
        EXPECT_NEAR(odo.getYVel(), 0.4f, 1e-6f);
    }
}


TEST_F(AutoDriveCommandTest, NavGoalsBeforeLocalizationAreDiscarded) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    goal(4, 3);
    command.execute();
    EXPECT_FLOAT_EQ(drive.getHostedTargetVelocity().magnitude(), 0);
    communication::UARTCommunication::ReceivedSerialMessage fixMessage{};
    const subsystems::Relocalize fix{1, 1};
    fixMessage.messageType = subsystems::RELOCALIZE;
    fixMessage.header.dataLength = sizeof(fix);
    std::memcpy(fixMessage.data, &fix, sizeof(fix));
    drivers.uart.messageReceiveCallback(fixMessage);
    jetson.checkApplyRelocalize();
    ASSERT_TRUE(odo.isNavigationLocalized());
    command.execute();
    EXPECT_FLOAT_EQ(drive.getHostedTargetVelocity().magnitude(), 0);
    goal(4, 3);
    command.execute();
    EXPECT_GT(drive.getHostedTargetVelocity().magnitude(), 0);
}

TEST_F(AutoDriveCommandTest, TravelHoldsAQuarterTurnAndSpinsOnlyAtTheGoal) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    odo.relocalizeTo(-5.25f, -0.635f);
    goal(-2.40f, -0.635f);  // the Starting Zone doorway leg
    command.execute();
    EXPECT_GT(drive.getHostedTargetVelocity().magnitude(), 0);
    EXPECT_LT(std::abs(spin()), 1.0f) << "squared up through the doorway, not spinning";
    // Within SPIN_START_RADIUS: spin; between the radii: keep spinning (hysteresis).
    for (const auto& [offset, spinning] : {std::pair{0.01f, true}, std::pair{0.25f, true},
            std::pair{0.40f, false}, std::pair{0.25f, false}, std::pair{0.01f, true}}) {
        odo.relocalizeTo(-2.40f - offset, -0.635f);
        goal(-2.40f, -0.635f);  // The publisher repeats the same goal at 10 Hz.
        command.execute();
        if (spinning) {
            EXPECT_GT(spin(), 1.0f) << offset;
            EXPECT_FLOAT_EQ(translation(), 0);
        } else {
            EXPECT_LT(std::abs(spin()), 1.0f) << offset;
            EXPECT_GT(translation(), 0);
        }
    }
}

TEST_F(AutoDriveCommandTest, TravelAcquiresAndMaintainsQuarterTurnHeading) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    odo.relocalizeTo(-5.25f, -3.0f);
    goal(-5.25f, -3.0f);
    command.execute();
    ASSERT_GT(spin(), 1.0f);

    goal(-5.25f, -0.635f);
    chassisYaw(0, 8.0f);
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
    EXPECT_LT(std::abs(spin()), 1.0f);

    chassisYaw(0.3f, 0);
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
    EXPECT_LT(spin(), -1.0f);

    chassisYaw(0, 0);
    command.execute();
    EXPECT_GT(translation(), 0);

    chassisYaw(0, 0.6f);
    command.execute();
    EXPECT_GT(translation(), 0);

    chassisYaw(0.08f, 0.0f);
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);

    chassisYaw(0, 0.6f);
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);

    chassisYaw(0, 0);
    command.execute();
    EXPECT_GT(translation(), 0);

    chassisYaw(0, -2.0f);
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
}

TEST_F(AutoDriveCommandTest, SpinWaitsForPrecisionArrivalAndBraking) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    odo.relocalizeTo(-5.25f, -0.695f);
    goal(-5.25f, -0.635f);
    command.execute();
    EXPECT_GT(translation(), 0);
    EXPECT_NEAR(spin(), 0, 1e-3f);

    odo.relocalizeTo(-5.25f, -0.645f);
    hosted::sensors.podVy = 0.4f;
    command.execute();
    EXPECT_GT(translation(), 0);
    EXPECT_NEAR(spin(), 0, 1e-3f);

    hosted::sensors.podVy = 0;
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
    EXPECT_GT(spin(), 1.0f);

    goal(-5.25f, -0.80f);  // A new goal inside the spin stop radius still exits spin.
    command.execute();
    EXPECT_GT(translation(), 0);
    EXPECT_NEAR(spin(), 0, 1e-3f);
}

TEST_F(AutoDriveCommandTest, NewLegCorrectsTowardItsCentrelineWhileAdvancing) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    odo.relocalizeTo(-5.25f, -0.68f);
    goal(-5.25f, -0.635f);
    command.execute();
    ASSERT_LT(translation(), 0.15f);

    goal(-2.4f, -0.635f);
    command.execute();
    const auto entry = drive.getHostedTargetVelocity();
    EXPECT_NEAR(entry.getX(), 0.5f, 0.01f);
    EXPECT_NEAR(entry.getY(), 0.09f, 0.01f);
    EXPECT_NEAR(spin(), 0, 1e-3f);

    odo.relocalizeTo(-5.05f, -0.64f);
    goal(-2.4f, -0.635f);
    command.execute();
    EXPECT_GT(translation(), entry.magnitude());
    EXPECT_LT(translation(), 1.0f);
    EXPECT_NEAR(spin(), 0, 1e-3f);

    odo.relocalizeTo(-4.25f, -0.635f);
    command.execute();
    EXPECT_GT(translation(), 1.0f);
}

TEST_F(AutoDriveCommandTest, ReversingToThePreviousGoalLeavesTheCornerImmediately) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    command.initialize();
    odo.relocalizeTo(-5.25f, -2.5f);
    goal(-5.25f, -3.0f);
    command.execute();
    goal(-5.25f, -0.635f);
    command.execute();

    odo.relocalizeTo(-5.25f, -0.68f);
    goal(-5.25f, -3.0f);
    command.execute();
    EXPECT_GT(translation(), 1.0f);
    EXPECT_NEAR(spin(), 0, 1e-3f);
}

TEST_F(AutoDriveCommandTest, HostedYawHomesAcrossTheRotorWrapAndKeepsTrackingTurns) {
    constexpr uint16_t ticksPerTurn = 8192;
    constexpr float radiansPerTick = 2 * PI / (ticksPerTurn * YAW_TOTAL_RATIO);
    yawMotorFeedback(ticksPerTurn - 4);
    yawMotorFeedback(ticksPerTurn - 4);
    EXPECT_NEAR(gimbal.getYawEncoderValue(), -4 * radiansPerTick, 1e-5f);

    for (uint16_t ticks = 1024; ticks <= 2 * ticksPerTurn; ticks += 1024) {
        yawMotorFeedback(ticks % ticksPerTurn);
        EXPECT_NEAR(gimbal.getYawEncoderValue(), ticks * radiansPerTick, 1e-5f);
    }
}

TEST_F(AutoDriveCommandTest, CountdownSpinsInPlaceAndPreGameHolds) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo);
    drive.refresh();
    command.initialize();
    odo.relocalizeTo(-5.25f, -3.0f);
    stage(RefSerialData::Rx::GameStage::COUNTDOWN);
    goal(-5.25f, -0.635f);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 9.0f);
    hosted::timeMs = 200;
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 9.0f);
    EXPECT_NEAR(drive.getHostedTargetVelocity().magnitude(), 0, 1e-3f);
    stage(RefSerialData::Rx::GameStage::PREMATCH);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 0);
    EXPECT_NEAR(drive.getHostedTargetVelocity().magnitude(), 0, 1e-3f);
    stage(RefSerialData::Rx::GameStage::IN_GAME);
    command.execute();
    EXPECT_GT(translation(), 0);
}

TEST_F(AutoDriveCommandTest, SawtoothRampsDuringCountdownAndRestartsAtTheGoal) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo, {true, 1000, 4.0f, 12.0f});
    drive.refresh();
    command.initialize();
    odo.relocalizeTo(-5.25f, -3.0f);
    stage(RefSerialData::Rx::GameStage::COUNTDOWN);
    goal(-5.25f, -0.635f);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 4.0f);

    hosted::timeMs = 500;
    goal(-5.25f, -0.6f);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 8.0f);
    EXPECT_FLOAT_EQ(translation(), 0);

    hosted::timeMs = 999;
    command.execute();
    EXPECT_NEAR(spin(), 11.992f, 1e-5f);
    hosted::timeMs = 1000;
    stage(RefSerialData::Rx::GameStage::COUNTDOWN);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 4.0f);

    stage(RefSerialData::Rx::GameStage::IN_GAME);
    command.execute();
    EXPECT_GT(translation(), 0);
    EXPECT_NEAR(spin(), 0, 1e-3f);

    hosted::timeMs = std::numeric_limits<uint32_t>::max() - 499;
    odo.relocalizeTo(-5.25f, -0.6f);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 4.0f);
    EXPECT_FLOAT_EQ(translation(), 0);
    hosted::timeMs = 0;  // 500 ms after spin started, across the boot clock rollover.
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 8.0f);
}

TEST_F(AutoDriveCommandTest, ManualSawtoothPreservesDirectionAndRestartsAfterYawFeedbackLoss) {
    DrivetrainDriveCommand command(
        &drivers, &drive, &gimbal, BEYBLADE, CONTROLLER, {true, 800, 3.0f, 9.0f});
    drive.linearVelocityMultiplierTimes100 = 0;
    drive.refresh();
    command.initialize();
    hosted::timeMs = 1;
    yawMotorFeedback(0);
    ASSERT_TRUE(gimbal.isYawMotorOnline());
    command.execute();
    EXPECT_FLOAT_EQ(spin(), -3.0f);

    hosted::timeMs = 401;
    yawMotorFeedback(0);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), -6.0f);

    hosted::timeMs = 601;
    ASSERT_FALSE(gimbal.isYawMotorOnline());
    command.execute();
    EXPECT_FLOAT_EQ(spin(), 0);

    yawMotorFeedback(0);
    command.execute();
    EXPECT_FLOAT_EQ(spin(), -3.0f);
}

// Goals at 10 Hz until `silentFrom`, then none until `resumeAt`; one execute per ms.
// Returns the commanded chassis velocity of every tick.
std::vector<Pose2d> AutoDriveCommandTest::driveWithGoalGap(
    AutoDriveCommand& command, uint32_t silentFrom, uint32_t resumeAt, uint32_t end) {
    odo.relocalizeTo(-5.25f, -0.635f);
    command.initialize();
    std::vector<Pose2d> commanded;
    const uint32_t start = hosted::timeMs;
    for (uint32_t t = 0; t < end; ++t) {
        hosted::timeMs = start + t;
        if (t % 100 == 0 && (t < silentFrom || t >= resumeAt)) goal(-2.40f, -0.635f);
        command.execute();
        commanded.push_back(drive.getHostedTargetVelocity());
    }
    return commanded;
}

// Issue #188: with the timeout off (the default), a dead route node leaves the sentry driving.
TEST_F(AutoDriveCommandTest, DefaultKeepsDrivingToTheLastGoalAfterGoalsStop) {
    ASSERT_EQ(AutoDriveCommand::NAV_GOAL_TIMEOUT_MS, 0U);
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand silent(&drivers, &drive, &gimbal, &jetson, &odo);
    const auto withoutGoals = driveWithGoalGap(silent, 1, 60000, 60000);
    EXPECT_GT(withoutGoals.back().magnitude(), 1.0f);
    AutoDriveCommand steady(&drivers, &drive, &gimbal, &jetson, &odo);
    const auto withGoals = driveWithGoalGap(steady, 60000, 60000, 60000);
    for (size_t i = 0; i < withGoals.size(); ++i) {
        ASSERT_EQ(withoutGoals[i].getX(), withGoals[i].getX()) << i;
        ASSERT_EQ(withoutGoals[i].getY(), withGoals[i].getY()) << i;
        ASSERT_EQ(withoutGoals[i].getRotation(), withGoals[i].getRotation()) << i;
    }
}

TEST_F(AutoDriveCommandTest, GoalTimeoutStopsTranslationAndTheNextGoalResumesIt) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo, {}, 1000);
    // The last goal before the gap arrives at 500 ms.
    const auto commanded = driveWithGoalGap(command, 501, 4000, 4200);
    EXPECT_GT(commanded[1500].magnitude(), 1.0f) << "exactly the timeout is still fresh";
    for (size_t i = 1501; i < 4000; ++i) {
        ASSERT_EQ(commanded[i].magnitude(), 0) << i;
        ASSERT_LT(std::abs(commanded[i].getRotation()), 1.0f) << i << ": hold the heading, do not spin";
    }
    EXPECT_GT(commanded[4000].magnitude(), 1.0f);
    EXPECT_GT(commanded.back().magnitude(), 1.0f);
}

TEST_F(AutoDriveCommandTest, GapsShorterThanTheGoalTimeoutChangeNothing) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand steady(&drivers, &drive, &gimbal, &jetson, &odo, {}, 1000);
    const auto expected = driveWithGoalGap(steady, 3000, 3000, 3000);
    AutoDriveCommand gappy(&drivers, &drive, &gimbal, &jetson, &odo, {}, 1000);
    const auto commanded = driveWithGoalGap(gappy, 501, 1500, 3000);  // nine goals lost
    for (size_t i = 0; i < expected.size(); ++i) {
        ASSERT_EQ(commanded[i].getX(), expected[i].getX()) << i;
        ASSERT_EQ(commanded[i].getY(), expected[i].getY()) << i;
        ASSERT_EQ(commanded[i].getRotation(), expected[i].getRotation()) << i;
        ASSERT_GT(commanded[i].magnitude(), 0) << i;
    }
}

TEST_F(AutoDriveCommandTest, GoalTimeoutKeepsAnArrivedSpinButNeverChasesAStaleGoal) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo, {}, 1000);
    command.initialize();
    odo.relocalizeTo(-2.40f, -0.635f);
    goal(-2.40f, -0.635f);
    command.execute();
    ASSERT_GT(spin(), 1.0f);
    hosted::timeMs += 5000;
    command.execute();
    EXPECT_GT(spin(), 1.0f);
    EXPECT_FLOAT_EQ(translation(), 0);

    odo.relocalizeTo(-2.90f, -0.635f);  // shoved out of the spin radius
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
    EXPECT_LT(std::abs(spin()), 1.0f);
    goal(-2.40f, -0.635f);
    command.execute();
    EXPECT_GT(translation(), 0);
}

TEST_F(AutoDriveCommandTest, GoalTimeoutSurvivesTheClockRollover) {
    subsystems::JetsonSubsystem jetson(&drivers, &gimbal, &odo);
    AutoDriveCommand command(&drivers, &drive, &gimbal, &jetson, &odo, {}, 1000);
    command.initialize();
    odo.relocalizeTo(-5.25f, -0.635f);
    hosted::timeMs = std::numeric_limits<uint32_t>::max() - 499;
    goal(-2.40f, -0.635f);
    command.execute();
    hosted::timeMs = 500;  // 1000 ms later
    command.execute();
    EXPECT_GT(translation(), 0);
    hosted::timeMs = 501;
    command.execute();
    EXPECT_FLOAT_EQ(translation(), 0);
}
}  // namespace commands
