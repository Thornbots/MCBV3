// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// Built once per robot by tools/test_hosted_cpp.sh.
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>
#include "hosted/clock.hpp"
#include "hosted/uart.hpp"
#include "robots/RobotControl.hpp"

namespace {
namespace pitch = subsystems::pitch;
constexpr float DEG = PI / 180;
constexpr int OFFLINE_MS = 300;
// Output of a head at rest on its target, and how far friction compensation and two encoder steps move it.
const int PITCH_HOLD = static_cast<int>(1000 * pitch::RA * pitch::KF);
const int PITCH_SLACK = static_cast<int>(1000 * (pitch::RA * pitch::KSTATIC + 2 * (2 * PI / 8192 / PITCH_RATIO) * pitch::KP * (pitch::KV + pitch::RA * pitch::KPV)));

int peak(const std::vector<int>& output) {
    int most = 0;
    for (int value : output) most = std::max(most, std::abs(value));
    return most;
}
std::string firstTicks(const std::vector<int>& output) {
    std::string text;
    for (size_t i = 0; i < std::min<size_t>(output.size(), 12); ++i) text += std::to_string(output[i]) + " ";
    return text;
}

// Commands a fixed heading, as auto-aim does.
class AimAhead : public tap::control::Command {
public:
    explicit AimAhead(subsystems::GimbalSubsystem* gimbal) : gimbal(gimbal) { addSubsystemRequirement(gimbal); }
    void initialize() override {}
    void execute() override { gimbal->setAnglesWithRates(0, 0, 0, 0); }
    void end(bool) override {}
    bool isFinished() const override { return false; }
    const char* getName() const override { return "aim ahead"; }

private:
    subsystems::GimbalSubsystem* gimbal;
};

class GimbalReconnectTest : public ::testing::Test {
protected:
    src::Drivers drivers;
    RobotControl control{&drivers};
    bool remoteOn = false, yawPowered = true, pitchPowered = true;
    float yaw = 0, yawRate = 0;          // rad, rad/s, counterclockwise
    float pitchAngle = 0;                // rad, positive down
    std::vector<int> yawOutput, pitchOutput;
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

    // Right switch middle (controller drive), left switch middle (stick look).
    void sendRemote() {
        uint64_t bits = 0;
        for (int i = 0; i < 4; ++i) bits |= uint64_t{1024} << (11 * i);
        bits |= uint64_t{0xF} << 44;
        uint8_t remote[18]{};
        for (int i = 0; i < 6; ++i) remote[i] = bits >> (8 * i);
        remote[17] = 4;
        const auto queue = hosted::timeMs > 100 && !drivers.remote.isConnected() ? hosted::queueUartAfterDiscard : hosted::queueUart;
        queue(tap::communication::serial::Uart::Uart3, remote, sizeof(remote));
    }
    static void feed(tap::motor::DjiMotor& motor, float rotor, float rotorRate) {
        const double turns = rotor / (2 * M_PI);
        const auto ticks = static_cast<uint16_t>(std::lround((turns - std::floor(turns)) * 8192) % 8192);
        const auto rpm = static_cast<uint16_t>(static_cast<int16_t>(std::lround(rotorRate * 60 / (2 * M_PI))));
        modm::can::Message message(motor.getMotorIdentifier(), 8);
        const uint8_t bytes[8] = {static_cast<uint8_t>(ticks >> 8), static_cast<uint8_t>(ticks), static_cast<uint8_t>(rpm >> 8), static_cast<uint8_t>(rpm), 0, 0, 25, 0};
        std::copy(bytes, bytes + 8, message.data);
        motor.processMessage(message);
    }
    void tick() {
        if (remoteOn && hosted::timeMs % 10 == 0) sendRemote();
        drivers.remote.read();
        if (yawPowered) feed(control.hardware.yawMotor, yaw * YAW_TOTAL_RATIO, yawRate * YAW_TOTAL_RATIO);
        auto& pitchMotor = control.hardware.pitchMotor;
        const int mount = pitchMotor.isMotorInverted() ? -1 : 1;
        if (pitchPowered) feed(pitchMotor, mount * (pitchAngle + PITCH_OFFSET) * PITCH_RATIO, 0);
        hosted::sensors.yaw = yaw;
        hosted::sensors.yawRate = yawRate;
        drivers.commandScheduler.run();
        control.update();
        yawOutput.push_back(control.hardware.yawMotor.getOutputDesired());
        pitchOutput.push_back(mount * pitchMotor.getOutputDesired());
        ++hosted::timeMs;
    }
    void run(int ms) {
        for (int i = 0; i < ms; ++i) tick();
    }
    void clearOutputs() {
        yawOutput.clear();
        pitchOutput.clear();
    }
    void startHolding() {
        run(50);
        remoteOn = true;
        run(300);
        ASSERT_TRUE(drivers.remote.isConnected());
        ASSERT_EQ(yawOutput.back(), 0);
        ASSERT_NEAR(pitchOutput.back(), PITCH_HOLD, PITCH_SLACK);
    }
    void pushYaw(float angle, int ms = 200) {
        yawRate = angle / (ms * 0.001f);
        for (int i = 0; i < ms; ++i) {
            yaw += yawRate * 0.001f;
            tick();
        }
        yawRate = 0;
    }
    void pushPitch(float angle, int ms = 200) {
        for (int i = 0; i < ms; ++i) {
            pitchAngle += angle / ms;
            tick();
        }
    }
    float yawTargetError() { return std::remainder(control.gimbal.getHostedTargetYaw() - yaw, 2 * PI); }
};

TEST_F(GimbalReconnectTest, YawHasNoOutputLeftOverFromBeforeReconnect) {
    startHolding();
    for (float push : {60.0f, -100.0f, 15.0f}) {
        SCOPED_TRACE(push);
        yawPowered = false;
        run(OFFLINE_MS);
        ASSERT_FALSE(control.gimbal.isYawMotorOnline());
        pushYaw(push * DEG);
        run(100);
        clearOutputs();
        yawPowered = true;
        tick();
        ASSERT_NEAR(yawTargetError(), 0, 1e-5f);
        run(200);
        ASSERT_NEAR(yawTargetError(), 0, 1e-5f);
        EXPECT_EQ(peak(yawOutput), 0) << "first ticks: " << firstTicks(yawOutput);
    }
    clearOutputs();
    pushYaw(3 * DEG, 50);
    run(20);
    EXPECT_LT(yawOutput.back(), -100);
}

TEST_F(GimbalReconnectTest, YawOnlyBrakesAHeadStillMovingAtReconnect) {
    startHolding();
    yawPowered = false;
    run(OFFLINE_MS);
    pushYaw(45 * DEG);
    clearOutputs();
    yawPowered = true;
    pushYaw(10 * DEG, 50);
    EXPECT_LE(*std::max_element(yawOutput.begin(), yawOutput.end()), 0) << firstTicks(yawOutput);
    EXPECT_LT(*std::min_element(yawOutput.begin(), yawOutput.end()), 0);
}

TEST_F(GimbalReconnectTest, SendsNothingToAnOfflineYawMotor) {
    startHolding();
    yawPowered = false;
    run(OFFLINE_MS);
    clearOutputs();
    pushYaw(60 * DEG);
    EXPECT_EQ(peak(yawOutput), 0);
}

TEST_F(GimbalReconnectTest, YawStillReturnsToACommandedHeading) {
    startHolding();
    AimAhead aim(&control.gimbal);
    drivers.commandScheduler.addCommand(&aim);
    run(50);
    yawPowered = false;
    run(OFFLINE_MS);
    pushYaw(30 * DEG);
    clearOutputs();
    yawPowered = true;
    run(100);
    ASSERT_TRUE(drivers.commandScheduler.isCommandScheduled(&aim));
    EXPECT_EQ(yawOutput.front(), 0);
    EXPECT_LT(yawOutput.back(), -1000) << firstTicks(yawOutput);
}

TEST_F(GimbalReconnectTest, PitchDropsWithThePowerAndReturnsToItsTarget) {
    startHolding();
    const float target = control.gimbal.getPrevTargetPitch();
    pitchPowered = false;
    run(OFFLINE_MS);
    pushPitch(10 * DEG);
    clearOutputs();
    pitchPowered = true;
    run(100);
    EXPECT_FLOAT_EQ(control.gimbal.getPrevTargetPitch(), target);
    EXPECT_LT(pitchOutput.back(), PITCH_HOLD - PITCH_SLACK - 500) << firstTicks(pitchOutput);
}
}  // namespace
