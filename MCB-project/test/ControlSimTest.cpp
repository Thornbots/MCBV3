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
    double brake = 0, medianBrake = 0, medianTurn = 0;  // pitch only
};
double median(std::vector<double> x) {
    std::sort(x.begin(), x.end());
    return x[x.size() / 2];
}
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
    std::vector<double> brakes, turns;
    for (const PlantParams& p : plants()) {
        brakes.push_back(brakingError(p, c));
        turns.push_back(turnError(p, c));
        w.shake = std::max(w.shake, patrolShake(p, c).pose);
        w.tracking = std::max(w.tracking, tracking(p, c).pitch);
        w.parked = std::max(w.parked, pitchStep(p, c).parked);
        const Margins m = margins(p, c, true);
        w.phaseDeg = std::min(w.phaseDeg, m.phaseDeg);
        w.gainDb = std::min(w.gainDb, m.gainDb);
    }
    w.brake = *std::max_element(brakes.begin(), brakes.end());
    w.medianBrake = median(brakes);
    w.medianTurn = median(turns);
    return w;
}
void print(const char* name, const Worst& w) {
    std::printf("%s: shake %.2f kick %.2f tracking %.2f parked %.2f spin %.2f deg, margins %.0f deg %.1f dB\n",
                name, w.shake, w.kick, w.tracking, w.parked, w.spin, w.phaseDeg, w.gainDb);
    if (w.brake > 0) std::printf("    4 deg braking %.2f median %.2f worst, turning %.2f median\n",
                                 w.medianBrake, w.brake, w.medianTurn);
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

// Mean parked pitch over the plants, deg nose-down of the setpoint, approached from both sides.
double parkedSag(const LoopConfig& c) {
    double sum = 0;
    int n = 0;
    for (const PlantParams& p : plants()) {
        for (double from : {-0.1, 0.1}) {
            const Trace t = run(p, c, 4, [from](double s) { Drive d; d.pitch = s < 1.5 ? from : 0; return d; });
            sum += mean(slice(t.posePitch, t.posePitch.size() - 400, t.posePitch.size()));
            ++n;
        }
    }
    return sum / n;
}
// SHOT_PITCH_DOWN_BIAS moves every shot by whatever the head sags, so it is only right for
// one set of gains. The robot sagged 1.02-1.12 deg with the old ones (RobotData.hpp).
TEST(ControlSimLimits, HeadParksWhereTheShotBiasAssumes) {
    const double before = parkedSag(nightly2026()), now = parkedSag(LoopConfig{});
    std::printf("parked sag: %.2f deg before 2026-12-26, %.2f now\n", before, now);
    EXPECT_NEAR(before, 1.07, 0.1);
    EXPECT_NEAR(now, 0, 0.2);
}

// Both positions of the chicken-mode switch must be stable, so it can be turned off safely.
bool pitchMeetsLimits(const Worst& w) {
    return w.shake < 0.15 && w.tracking < 1.2 && w.parked < 1.1 && w.medianTurn < 0.8 && w.phaseDeg > 35 &&
           w.gainDb > 3;
}
TEST(ControlSimLimits, PitchLoopWithChickenModeOn) {
    LoopConfig c;
    c.holdsWorld = true;
    const Worst w = worstPitch(c);
    print("pitch, chicken mode on", w);
    EXPECT_TRUE(pitchMeetsLimits(w));
    EXPECT_LT(w.medianBrake, 1.2);  // of a 4 deg tilt
    EXPECT_LT(w.brake, 3.2);
}
TEST(ControlSimLimits, PitchLoopWithChickenModeOff) {
    LoopConfig c;
    c.holdsWorld = false;
    const Worst w = worstPitch(c);
    print("pitch, chicken mode off", w);
    EXPECT_TRUE(pitchMeetsLimits(w));
    EXPECT_GT(w.medianBrake, 3.5);  // the barrel follows the chassis
}
TEST(ControlSimLimits, PitchLimitsRejectOldGains) {
    for (const auto& [name, c] : {std::pair{"pitch, 2026-12-13 chicken mode", shaky2026Chicken()},
                                  std::pair{"pitch, nightly gains", nightly2026()},
                                  std::pair{"pitch, nightly gains, 3 Hz chicken mode", nightly2026Chicken()}}) {
        const Worst w = worstPitch(c);
        print(name, w);
        EXPECT_FALSE(pitchMeetsLimits(w)) << name;
        EXPECT_LT(w.phaseDeg, 20) << name;
    }
}

// The board's IMU axes are unverified. Swapped or reversed they must not make it shake.
TEST(ControlSimLimits, WrongImuAxesStayBounded) {
    LoopConfig c;
    c.holdsWorld = true;
    for (double mount : {kPi / 2, -kPi / 2, kPi}) {
        double brake = 0, ringing = 0;
        for (PlantParams p : plants()) {
            p.imuMountError = mount;
            brake = std::max(brake, brakingError(p, c));
            const Trace t = run(p, c, 5, [](double s) {
                Drive d;
                d.baseMoment = s < 2 ? 20 * std::sin(2 * kPi * 3 * s) : 0;
                return d;
            });
            ringing = std::max(ringing, bandRms(slice(t.pitch, 3000, 5000), 2, 15));
        }
        std::printf("IMU axes turned %.0f deg: 4 deg braking %.2f, ringing %.2f deg\n", mount / kDeg, brake, ringing);
        EXPECT_LT(brake, mount == kPi ? 11 : 5.2);  // reversed doubles the tilt
        EXPECT_LT(ringing, 0.2);
    }
}
