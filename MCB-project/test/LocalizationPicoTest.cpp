// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <cstring>
#include <deque>
#include "communication/I2cRecovery.hpp"
#include "communication/LocalizationPico.hpp"
#include "communication/mt6701.hpp"
#include "hosted/clock.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"
#include "util/SentryBuzzer.hpp"

namespace {
struct PicoMaster {
    inline static bool needsReinit = false, accept = true;
    inline static modm::I2cTransaction* active = nullptr;
    static modm::I2cMaster::Error getErrorState() { return modm::I2cMaster::Error::SoftwareReset; }
    static bool start(modm::I2cTransaction* transaction, modm::I2c::ConfigurationHandler) {
        if (!accept || !transaction->attaching()) return false;
        active = transaction;
        return true;
    }
    // Mirrors I2CCommunication::refresh(): detach the active client, then reinitialize.
    static void reset() {
        if (active) active->detaching(modm::I2c::DetachCause::ErrorCondition);
        active = nullptr;
        needsReinit = false;
    }
    static void complete() {
        const float values[4] = {1, 2, 3, 4};
        auto reading = active->reading();
        std::memcpy(reading.buffer, values, sizeof(values));
        active->detaching(modm::I2c::DetachCause::NormalStop);
        active = nullptr;
    }
};
class PicoFreshnessTest : public ::testing::Test {
protected:
    communication::LocalizationPico<PicoMaster> pico;
    void SetUp() override {
        hosted::timeMs = 0;
        PicoMaster::active = nullptr;
        PicoMaster::needsReinit = false;
        PicoMaster::accept = true;
    }
    void TearDown() override { PicoMaster::active = nullptr; }
    // Each call is one read that completes at `now`; a read the previous call left
    // outstanding is detached first, as I2CCommunication::refresh() would do.
    void succeedAt(uint32_t now) {
        hosted::timeMs = now;
        PicoMaster::reset();
        pico.run();
        ASSERT_NE(PicoMaster::active, nullptr);
        PicoMaster::complete();
        pico.run();
    }
    subsystems::OdomStatus statusAt(uint32_t now) {
        return pico.isFresh(now, STALE_MS) ? subsystems::ODOM_PODS : subsystems::ODOM_I2C_DEAD;
    }
    static constexpr uint32_t TIMEOUT_MS = communication::PICO_READ_TIMEOUT_MS;
    static constexpr uint32_t STALE_MS = 500;  // JetsonSubsystem::POD_STALE_MS
};
TEST_F(PicoFreshnessTest, NoSuccessReportsDeadIncludingHungFirstRead) {
    EXPECT_EQ(statusAt(0), 2);
    pico.run();
    hosted::timeMs = 1000;
    pico.run();
    EXPECT_EQ(statusAt(1000), 2);
}
TEST_F(PicoFreshnessTest, SuccessIsHealthyUntilExactlyFiveHundredMilliseconds) {
    succeedAt(100);
    EXPECT_FLOAT_EQ(pico.getY(), 2);
    EXPECT_EQ(statusAt(100), 0);
    EXPECT_EQ(statusAt(599), 0);
    hosted::timeMs = 600;
    pico.run(); // The next read remains hung; polling must not refresh freshness.
    EXPECT_EQ(statusAt(600), 2);
    EXPECT_EQ(statusAt(601), 2);
}
TEST_F(PicoFreshnessTest, MeasuredSentryCadenceStaysHealthy) {
    for (uint32_t t = 100; t <= 100 + 10 * 260; t += 260) {
        succeedAt(t);
        EXPECT_EQ(statusAt(t + 259), 0);
    }
}
TEST_F(PicoFreshnessTest, LaterSuccessRefreshesAge) {
    succeedAt(100);
    succeedAt(400);
    EXPECT_EQ(statusAt(899), 0);
    EXPECT_EQ(statusAt(900), 2);
}
TEST_F(PicoFreshnessTest, FreshnessSurvivesUnsignedClockRollover) {
    succeedAt(UINT32_MAX - 249);
    EXPECT_EQ(statusAt(249), 0);
    EXPECT_EQ(statusAt(250), 2);
}
class PicoRecoveryTest : public PicoFreshnessTest {};
TEST_F(PicoRecoveryTest, HungFirstReadRequestsRecoveryAndCanSucceedAfterReset) {
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    hosted::timeMs = TIMEOUT_MS - 1;
    pico.run();
    EXPECT_FALSE(PicoMaster::needsReinit);
    hosted::timeMs = TIMEOUT_MS;
    pico.run();
    ASSERT_TRUE(PicoMaster::needsReinit);
    EXPECT_FALSE(pico.isFresh(TIMEOUT_MS, STALE_MS));
    PicoMaster::reset();
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::complete();
    pico.run();
    EXPECT_TRUE(pico.isFresh(TIMEOUT_MS, 50));
    EXPECT_FLOAT_EQ(pico.getY(), 2);
    EXPECT_TRUE(pico.isFresh(TIMEOUT_MS + 49, 50));
    EXPECT_FALSE(pico.isFresh(TIMEOUT_MS + 50, 50));
}
TEST_F(PicoRecoveryTest, StartupRecoveryOrphanDoesNotPermanentlyBlockPico) {
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    // The old STM32 recoverStuckBus discarded this pointer without detaching it.
    PicoMaster::active = nullptr;
    PicoMaster::reset();
    hosted::timeMs = 1;
    pico.run();
    EXPECT_EQ(PicoMaster::active, nullptr);
    hosted::timeMs = TIMEOUT_MS;
    pico.run();
    ASSERT_TRUE(PicoMaster::needsReinit);
    PicoMaster::reset();
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::complete();
    pico.run();
    EXPECT_TRUE(pico.isFresh(TIMEOUT_MS, 50));
}
TEST_F(PicoRecoveryTest, FirstReadCannotAttachRequestsRecovery) {
    PicoMaster::accept = false;
    pico.run();
    hosted::timeMs = TIMEOUT_MS;
    pico.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
    EXPECT_FALSE(pico.isFresh(TIMEOUT_MS, STALE_MS));
    PicoMaster::reset();
    PicoMaster::accept = true;
    pico.run();
    EXPECT_NE(PicoMaster::active, nullptr);
}
TEST_F(PicoRecoveryTest, FailedFirstReadDoesNotLatchTransactionInError) {
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::active->detaching(modm::I2c::DetachCause::ErrorCondition);
    PicoMaster::active = nullptr;
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::complete();
    pico.run();
    EXPECT_TRUE(pico.isFresh(0, 50));
}
TEST_F(PicoRecoveryTest, TimeoutSurvivesClockRollover) {
    hosted::timeMs = UINT32_MAX - 4;
    pico.run();
    hosted::timeMs = TIMEOUT_MS - 5;
    pico.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
}

TEST(I2cRecoveryGateTest, FirstRecoveryIsImmediateThenThrottledUntilCooldown) {
    PicoMaster::active = nullptr;
    PicoMaster::needsReinit = false;
    communication::I2cRecoveryGate<PicoMaster, 20> gate;
    int reinitCalls = 0;
    auto reinit = [&]() {
        ++reinitCalls;
        PicoMaster::reset();
    };

    EXPECT_FALSE(gate.poll(0, reinit));
    EXPECT_EQ(reinitCalls, 0);

    // First recovery at any timestamp runs without delay.
    PicoMaster::needsReinit = true;
    EXPECT_TRUE(gate.poll(0, reinit));
    EXPECT_EQ(reinitCalls, 1);
    EXPECT_FALSE(PicoMaster::needsReinit);

    // Repeated stuck-bus faults within cooldown do not spin GPIO recovery.
    PicoMaster::needsReinit = true;
    EXPECT_FALSE(gate.poll(0, reinit));
    EXPECT_FALSE(gate.poll(19, reinit));
    EXPECT_EQ(reinitCalls, 1);

    EXPECT_TRUE(gate.poll(20, reinit));
    EXPECT_EQ(reinitCalls, 2);
    EXPECT_FALSE(PicoMaster::needsReinit);
}

TEST(I2cRecoveryGateTest, CooldownSurvivesUnsignedClockRollover) {
    PicoMaster::active = nullptr;
    PicoMaster::needsReinit = true;
    communication::I2cRecoveryGate<PicoMaster, 20> gate;
    int reinitCalls = 0;
    auto reinit = [&]() {
        ++reinitCalls;
        PicoMaster::reset();
    };

    EXPECT_TRUE(gate.poll(UINT32_MAX - 5, reinit));
    PicoMaster::needsReinit = true;
    EXPECT_FALSE(gate.poll(UINT32_MAX, reinit));
    EXPECT_FALSE(gate.poll(13, reinit));
    EXPECT_TRUE(gate.poll(14, reinit));
    EXPECT_EQ(reinitCalls, 2);
}

TEST(I2cRecoveryGateTest, RefreshSkipsOdomWhenEncoderTriggersRecoveryAndRetriesAfterCooldown) {
    PicoMaster::active = nullptr;
    PicoMaster::needsReinit = false;
    communication::I2cRecoveryGate<PicoMaster, 20> gate;
    int reinitCalls = 0;
    int encoderCalls = 0;
    int odomCalls = 0;
    bool recoverySucceeds = false;

    auto reinit = [&]() {
        ++reinitCalls;
        if (recoverySucceeds) {
            PicoMaster::reset();
        } else {
            // Mirror a bus held low where recovery keeps needsReinit latched.
            PicoMaster::needsReinit = true;
        }
    };
    auto runEncoder = [&]() {
        ++encoderCalls;
        if (encoderCalls == 2) {
            PicoMaster::needsReinit = true;
        }
    };
    auto runOdom = [&]() { ++odomCalls; };

    // Healthy refresh runs both encoder and odom.
    gate.refresh(0, reinit, runEncoder, runOdom);
    EXPECT_EQ(reinitCalls, 0);
    EXPECT_EQ(encoderCalls, 1);
    EXPECT_EQ(odomCalls, 1);

    // If encoder triggers needsReinit in this refresh, odom must not run.
    gate.refresh(1, reinit, runEncoder, runOdom);
    EXPECT_EQ(reinitCalls, 0);
    EXPECT_EQ(encoderCalls, 2);
    EXPECT_EQ(odomCalls, 1);

    // Next refresh runs recovery; failed bus release keeps needsReinit pending and skips both.
    gate.refresh(2, reinit, runEncoder, runOdom);
    EXPECT_EQ(reinitCalls, 1);
    EXPECT_TRUE(PicoMaster::needsReinit);
    EXPECT_EQ(encoderCalls, 2);
    EXPECT_EQ(odomCalls, 1);

    // Within cooldown, neither recovery nor transactions run.
    gate.refresh(21, reinit, runEncoder, runOdom);
    EXPECT_EQ(reinitCalls, 1);
    EXPECT_EQ(encoderCalls, 2);
    EXPECT_EQ(odomCalls, 1);

    // Once cooldown expires and lines release, recovery clears needsReinit and resumes polling.
    recoverySucceeds = true;
    gate.refresh(22, reinit, runEncoder, runOdom);
    EXPECT_EQ(reinitCalls, 2);
    EXPECT_FALSE(PicoMaster::needsReinit);
    EXPECT_EQ(encoderCalls, 3);
    EXPECT_EQ(odomCalls, 2);
}

TEST(MT6701RecoveryTest, HungReadRequestsRecoveryAndPreservesAngleAcrossSecondByteStall) {
    constexpr uint32_t TIMEOUT_MS = communication::ENCODER_READ_TIMEOUT_MS;
    hosted::timeMs = 0;
    PicoMaster::active = nullptr;
    PicoMaster::needsReinit = false;
    PicoMaster::accept = true;
    communication::MT6701<PicoMaster> encoder;

    auto completeByte = [](uint8_t byte) {
        ASSERT_NE(PicoMaster::active, nullptr);
        auto reading = PicoMaster::active->reading();
        ASSERT_EQ(reading.length, 1u);
        reading.buffer[0] = byte;
        PicoMaster::active->detaching(modm::I2c::DetachCause::NormalStop);
        PicoMaster::active = nullptr;
    };

    // Complete one healthy two-byte angle read: (0x55 << 6) | (0x3C >> 2) = 0x154F.
    encoder.run();
    completeByte(0x55);
    encoder.run();
    completeByte(0x3C);
    encoder.run();
    EXPECT_EQ(encoder.getRawAngle(), 0x154Fu);
    EXPECT_FALSE(PicoMaster::needsReinit);

    // Stall during the second byte read; after the deadline, encoder requests recovery and keeps prior angle.
    encoder.run();
    completeByte(0xAA);
    hosted::timeMs = 5;
    encoder.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    hosted::timeMs = TIMEOUT_MS + 4;
    encoder.run();
    EXPECT_FALSE(PicoMaster::needsReinit);
    hosted::timeMs = TIMEOUT_MS + 5;
    encoder.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
    EXPECT_EQ(encoder.getRawAngle(), 0x154Fu);

    // After bus recovery, the next full read succeeds cleanly.
    PicoMaster::reset();
    encoder.run();
    completeByte(0x12);
    encoder.run();
    completeByte(0x80);
    encoder.run();
    EXPECT_EQ(encoder.getRawAngle(), (0x12u << 6) | (0x80u >> 2));

    // Hung startWriteRead on first byte also requests recovery at the deadline across rollover.
    PicoMaster::reset();
    PicoMaster::accept = false;
    hosted::timeMs = UINT32_MAX - 4;
    communication::MT6701<PicoMaster> blockedEncoder;
    blockedEncoder.run();
    EXPECT_FALSE(PicoMaster::needsReinit);
    hosted::timeMs = TIMEOUT_MS - 6;
    blockedEncoder.run();
    EXPECT_FALSE(PicoMaster::needsReinit);
    hosted::timeMs = TIMEOUT_MS - 5;
    blockedEncoder.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
}

// One I2C master with modm's queueing: a transaction started while another is
// active waits its turn. Each device answers after a fixed time on the bus.
struct SharedBus {
    inline static bool needsReinit = false;
    inline static uint32_t picoReadMs = 0, activeSinceMs = 0;
    inline static int completedPicoReads = 0;
    inline static std::deque<modm::I2cTransaction*> queue;
    static bool start(modm::I2cTransaction* transaction, modm::I2c::ConfigurationHandler) {
        if (needsReinit || !transaction->attaching()) return false;
        if (queue.empty()) activeSinceMs = hosted::timeMs;
        queue.push_back(transaction);
        return true;
    }
    static void reset() {
        for (auto* transaction : queue) transaction->detaching(modm::I2c::DetachCause::ErrorCondition);
        queue.clear();
        needsReinit = false;
    }
    static void restart(uint32_t readMs) {
        queue.clear();
        needsReinit = false;
        picoReadMs = readMs;
        completedPicoReads = 0;
        hosted::timeMs = 0;
    }
    static void tick() {
        if (queue.empty()) return;
        auto* transaction = queue.front();
        auto reading = transaction->reading();
        const bool isPico = reading.length == 4 * sizeof(float);
        if (hosted::timeMs - activeSinceMs < (isPico ? picoReadMs : 1)) return;
        std::memset(reading.buffer, 0, reading.length);
        completedPicoReads += isPico;
        queue.pop_front();
        activeSinceMs = hosted::timeMs;
        transaction->detaching(modm::I2c::DetachCause::NormalStop);
    }
};

struct SharedBusRobot {
    communication::I2cRecoveryGate<SharedBus> gate;
    communication::MT6701<SharedBus> encoder;
    communication::LocalizationPico<SharedBus> pico;
    int recoveries = 0;
    void stepOneMs() {
        ++hosted::timeMs;
        SharedBus::tick();
        gate.refresh(
            hosted::timeMs,
            [this]() {
                ++recoveries;
                SharedBus::reset();
            },
            [this]() { encoder.run(); },
            [this]() { pico.run(); });
    }
};

// Issue #166: the measured sentry read time outlasted the old 10 ms deadlines,
// of either device, so every read was aborted and the pods stayed dead.
TEST(SharedBusTest, MeasuredSlowPicoReadsStayFreshBehindTheSharedEncoder) {
    for (const uint32_t readMs : {1U, 260U, 280U}) {
        SCOPED_TRACE(readMs);
        SharedBus::restart(readMs);
        SharedBusRobot robot;
        while (hosted::timeMs < 1000) robot.stepOneMs();
        while (hosted::timeMs < 10000) {
            robot.stepOneMs();
            ASSERT_TRUE(robot.pico.isFresh(hosted::timeMs, src::POD_STALE_MS)) << hosted::timeMs;
        }
        EXPECT_EQ(robot.recoveries, 0);
        EXPECT_GE(SharedBus::completedPicoReads, 30);
    }
}

TEST(SharedBusTest, HungPicoReadStillRecoversWithinOneSecond) {
    SharedBus::restart(UINT32_MAX);
    SharedBusRobot robot;
    while (hosted::timeMs < 500) robot.stepOneMs();
    EXPECT_EQ(robot.recoveries, 1);
    EXPECT_FALSE(robot.pico.isFresh(hosted::timeMs, src::POD_STALE_MS));
    SharedBus::reset();  // The Pico comes back at its healthy speed.
    SharedBus::picoReadMs = 260;
    while (hosted::timeMs < 1500) robot.stepOneMs();
    EXPECT_TRUE(robot.pico.isFresh(hosted::timeMs, src::POD_STALE_MS));
}
}
