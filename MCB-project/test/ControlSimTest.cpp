// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "test/control/Configs.hpp"
#include "test/control/FittedPlants.hpp"
#include "test/control/Metrics.hpp"
#include "test/control/RobotData.hpp"

// Limits on the shipped sentry gimbal loop over every fitted plant, loaded and light
// (README.md#control-sim). A gain change that breaks one fails here before a robot shakes.
namespace {
using namespace control_sim;

std::vector<PlantParams> plants() {
    std::vector<PlantParams> out;
    for (std::size_t i = 0; i < std::size(kFitted); ++i)
        for (bool light : {false, true}) out.push_back(fittedPlant(i, light));
    return out;
}

// Worst value over the plants; margins are worst when low.
struct Worst {
    double shake = 0, kick = 0, tracking = 0, parked = 0, spin = 0, phaseDeg = 180, gainDb = 99;
};
Worst worstYaw(const LoopConfig& c) {
    Worst w;
    for (const PlantParams& p : plants()) {
        w.shake = std::max(w.shake, patrolShake(p, c).yaw);
        w.kick = std::max(w.kick, kickShake(p, c));
        w.tracking = std::max(w.tracking, tracking(p, c).yaw);
        w.parked = std::max(w.parked, yawStep(p, c).parked);
        w.spin = std::max(w.spin, sawtoothSpin(p, c).yawPeak);
        const Margins m = margins(p, c, false);
        w.phaseDeg = std::min(w.phaseDeg, m.phaseDeg);
        w.gainDb = std::min(w.gainDb, m.gainDb);
    }
    return w;
}
Worst worstPitch(const LoopConfig& c) {
    Worst w;
    for (const PlantParams& p : plants()) {
        w.shake = std::max(w.shake, patrolShake(p, c).pose);
        w.tracking = std::max(w.tracking, tracking(p, c).pitch);
        w.parked = std::max(w.parked, pitchStep(p, c).parked);
        const Margins m = margins(p, c, true);
        w.phaseDeg = std::min(w.phaseDeg, m.phaseDeg);
        w.gainDb = std::min(w.gainDb, m.gainDb);
    }
    return w;
}
void print(const char* name, const Worst& w) {
    std::printf("%s: shake %.2f kick %.2f tracking %.2f parked %.2f spin %.2f deg, margins %.0f deg %.1f dB\n",
                name, w.shake, w.kick, w.tracking, w.parked, w.spin, w.phaseDeg, w.gainDb);
}
}  // namespace

// The plant's yaw axis obeys Newton: constant current, no friction or back-EMF limit.
TEST(ControlSimPlant, YawAcceleratesAsTorqueOverInertia) {
    PlantParams p;
    p.linear = true;
    p.yawViscous = 0;
    GimbalPlant plant(p);
    const double amps = 1;
    for (int i = 0; i < 500; ++i) plant.step(amps * 819.2, 0, 0, 0);
    const double expected = GimbalPlant::kYawTorque * amps * 0.5 / (p.yawLoadJ + p.yawRotorJ);
    EXPECT_NEAR(plant.worldYawRate(), expected, 0.03 * expected);
}

// Each plant still does what the robot did, so an edit to the sim cannot drift away.
TEST(ControlSimPlant, FittedPlantsReproduceTheRobot) {
    for (std::size_t i = 0; i < std::size(kFitted); ++i) {
        EXPECT_TRUE(matchesYaw(kFitted[i])) << "row " << i;
        EXPECT_TRUE(matchesPitch(kFitted[i])) << "row " << i;
    }
}

bool yawMeetsLimits(const Worst& w) {
    return w.shake < 0.35 && w.kick < 0.2 && w.tracking < 1.7 && w.parked < 1.1 && w.spin < 3.4 &&
           w.phaseDeg > 32 && w.gainDb > 8;
}
TEST(ControlSimLimits, ShippedYawLoop) {
    const Worst w = worstYaw(LoopConfig{});
    print("yaw", w);
    EXPECT_TRUE(yawMeetsLimits(w));
}
// Gains that shook on the robot must fail, or the limits mean nothing: the 2026-12-13
// ones shook badly (#164), and lowering KPV to 1.8 calmed that without curing it.
TEST(ControlSimLimits, YawLimitsRejectTheGainsThatShook) {
    for (const auto& [name, c] : {std::pair{"yaw, 2026-12-13 gains", shaky2026()},
                                  std::pair{"yaw, KPV 1.8 without twist damping", nightly2026()}}) {
        const Worst w = worstYaw(c);
        print(name, w);
        EXPECT_FALSE(yawMeetsLimits(w)) << name;
        EXPECT_GT(w.shake, 0.7) << name;
        EXPECT_LT(w.gainDb, 2) << name;
    }
}

bool pitchMeetsLimits(const Worst& w) {
    return w.shake < 0.2 && w.tracking < 0.8 && w.parked < 1.6 && w.phaseDeg > 4 && w.gainDb > 4;
}
TEST(ControlSimLimits, ShippedPitchLoop) {
    const Worst w = worstPitch(LoopConfig{});
    print("pitch", w);
    EXPECT_TRUE(pitchMeetsLimits(w));
}
TEST(ControlSimLimits, PitchLimitsRejectTheChickenModeThatShook) {
    const Worst w = worstPitch(shaky2026Chicken());
    print("pitch, 2026-12-13 chicken mode", w);
    EXPECT_FALSE(pitchMeetsLimits(w));
    EXPECT_GT(w.shake, 0.6);
    EXPECT_LT(w.gainDb, 4);
}
