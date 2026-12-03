// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <cstring>
#include "communication/LocalizationPico.hpp"
#include "hosted/clock.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"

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
    hosted::timeMs = 9;
    pico.run();
    EXPECT_FALSE(PicoMaster::needsReinit);
    hosted::timeMs = 10;
    pico.run();
    ASSERT_TRUE(PicoMaster::needsReinit);
    EXPECT_FALSE(pico.isFresh(10, STALE_MS));
    PicoMaster::reset();
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::complete();
    pico.run();
    EXPECT_TRUE(pico.isFresh(10, 50));
    EXPECT_FLOAT_EQ(pico.getY(), 2);
    EXPECT_TRUE(pico.isFresh(59, 50));
    EXPECT_FALSE(pico.isFresh(60, 50));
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
    hosted::timeMs = 10;
    pico.run();
    ASSERT_TRUE(PicoMaster::needsReinit);
    PicoMaster::reset();
    pico.run();
    ASSERT_NE(PicoMaster::active, nullptr);
    PicoMaster::complete();
    pico.run();
    EXPECT_TRUE(pico.isFresh(10, 50));
}
TEST_F(PicoRecoveryTest, FirstReadCannotAttachRequestsRecovery) {
    PicoMaster::accept = false;
    pico.run();
    hosted::timeMs = 10;
    pico.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
    EXPECT_FALSE(pico.isFresh(10, STALE_MS));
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
    hosted::timeMs = 5;
    pico.run();
    EXPECT_TRUE(PicoMaster::needsReinit);
}
}
