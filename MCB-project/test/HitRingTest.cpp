// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include "hosted/clock.hpp"
#include "subsystems/ui/objects/HitRing.hpp"

namespace {
class HitRingTest : public ::testing::Test {
protected:
    static constexpr float QUARTER_TURN = hit_orientation::TWO_PI / 4;
    src::Drivers drivers;
    HitRing ring{&drivers, nullptr};

    void SetUp() override {
        hosted::timeMs = 0;
        hosted::sensors = {};
    }
    void TearDown() override { hosted::sensors = {}; }

    void hit(float headYaw, float yawEncoder, uint8_t panel) {
        hosted::sensors.yaw = headYaw;
        drivers.hitTracker.recordHit(drivers.bmi088.getYaw(), yawEncoder, panel);
        ring.update();
        drivers.hitTracker.beginControlCycle();
    }
    // Centre of the arc the UI would draw next, in degrees clockwise from the top.
    int drawnCentre() {
        ring.resetIteration();
        auto* arc = static_cast<Arc*>(ring.getNext());
        if (arc == nullptr) return -1;
        EXPECT_EQ(arc->endAngle - arc->startAngle, 10);
        return (arc->startAngle + 5) % 360;
    }
};
}

TEST_F(HitRingTest, EachPanelDrawsOnItsOwnSideAtAnyHeadYaw) {
    for (float headYaw : {0.0f, 1.0f, 3.0f, 6.2f}) {
        const int expected[] = {0, 270, 180, 90};  // front, left, back, right
        for (uint8_t panel = 0; panel < 4; ++panel) {
            SCOPED_TRACE(testing::Message() << "yaw " << headYaw << " panel " << int{panel});
            HitRing fresh{&drivers, nullptr};
            hosted::sensors.yaw = headYaw;
            drivers.hitTracker.recordHit(drivers.bmi088.getYaw(), 0, panel);
            fresh.update();
            fresh.resetIteration();
            auto* arc = static_cast<Arc*>(fresh.getNext());
            ASSERT_NE(arc, nullptr);
            EXPECT_EQ((arc->startAngle + 5) % 360, expected[panel]);
        }
    }
}

TEST_F(HitRingTest, ChassisAngleUnderTheHeadMovesTheRing) {
    hit(1.0f, QUARTER_TURN, 0);  // head is a quarter turn left of the chassis front
    EXPECT_EQ(drawnCentre(), 90);
}

TEST_F(HitRingTest, RingStaysOnTheHitWhileTheHeadTurns) {
    hit(0.0f, 0.0f, 0);
    ASSERT_EQ(drawnCentre(), 0);
    for (const auto& [yaw, centre] : {std::pair{QUARTER_TURN, 90}, {2 * QUARTER_TURN, 180}, {-QUARTER_TURN, 270}}) {
        hosted::sensors.yaw = yaw;
        ring.update();
        EXPECT_EQ(drawnCentre(), centre) << "head yaw " << yaw;
    }
}
