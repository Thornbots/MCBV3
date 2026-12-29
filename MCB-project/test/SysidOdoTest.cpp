// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// tools/test_hosted_cpp.sh builds this with -Dodo_sysid (MCBV3 #190).
#include <gtest/gtest.h>
#include <algorithm>
#include "hosted/clock.hpp"
#include "hosted/sensors.hpp"
#include "robots/sentry/SentryHardware.hpp"
#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/odometry/I2cOdometry.hpp"
#include "subsystems/odometry/OdometrySubsystem.hpp"

#ifndef odo_sysid
#error "Build with -Dodo_sysid."
#endif

namespace {
class SysidOdoTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    robots::SentryHardware hardware{&drivers};
    subsystems::DrivetrainSubsystem drive{&drivers, &hardware.driveMotor1, &hardware.driveMotor2,
        &hardware.driveMotor3, &hardware.driveMotor4};
    subsystems::GimbalSubsystem gimbal{&drivers, &hardware.yawMotor, &hardware.pitchMotor};
    subsystems::I2cOdometry pods{&drivers, &hardware.odoMotor};
    subsystems::OdometrySubsystem odo{&drivers, &pods, &gimbal};

    void SetUp() override {
        hosted::timeMs = 0;
        hosted::sensors = {};
    }
    void TearDown() override { hosted::sensors = {}; }
};

TEST_F(SysidOdoTest, ShakesTheOdometryMotorAndRecordsIt) {
    hosted::sensors.yawRate = 0.25f;
    int lowest = 0, highest = 0;
    double sum = 0;
    for (int i = 0; i < 10000; ++i) {
        odo.pointForwards();
        odo.refresh();
        ASSERT_EQ(hardware.odoMotor.getOutputDesired(), -voltageOdo) << "the motor is mounted inverted";
        ASSERT_FLOAT_EQ(velocityOdo, 0.25f);
        lowest = std::min(lowest, voltageOdo);
        highest = std::max(highest, voltageOdo);
        sum += voltageOdo;
    }
    EXPECT_GE(lowest, -odo::ODO_DIST_RANGE);
    EXPECT_LE(highest, odo::ODO_DIST_RANGE);
    EXPECT_LT(lowest, -0.95 * odo::ODO_DIST_RANGE);
    EXPECT_GT(highest, 0.95 * odo::ODO_DIST_RANGE);
    EXPECT_NEAR(sum / 10000, 0, 0.03 * odo::ODO_DIST_RANGE);

    pods.stopMotors();  // OdometryStopCommand, the default
    odo.refresh();
    EXPECT_EQ(hardware.odoMotor.getOutputDesired(), 0);
}

TEST_F(SysidOdoTest, WheelsGetNoCurrentInAnyDriveMode) {
    drive.refresh();
    drive.setTargetTranslation(Pose2d(2, 1, 3), false);
    for (auto* motor : drive.motorArray) EXPECT_EQ(motor->getOutputDesired(), 0);
    drive.setTargetPosition(Vector2d(5, 5), Pose2d(0, 0, 0), Pose2d(0, 0, 9));
    for (auto* motor : drive.motorArray) EXPECT_EQ(motor->getOutputDesired(), 0);
}
}  // namespace
