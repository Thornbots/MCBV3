// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <array>
#include <complex>
#include "Configs.hpp"
#include "Metrics.hpp"

// What the sentry did, and whether a plant does the same (README.md#control-sim).
// Shake: POSE at 90 Hz on 2026-12-13, MCBV3 #162 and #164. Traces and the pitch-to-yaw
// phase: bag_2 of 2026-12-06.
namespace control_sim {
using Row = std::array<double, 26>;  // columns: FittedPlants.hpp

inline PlantParams plantFrom(const Row& r, bool lightHopper) {
    PlantParams p;
    p.yawLoadJ = r[0] * (lightHopper ? r[1] : 1);
    p.yawRotorJ = r[2]; p.yawStiff = r[3]; p.yawStiffDamp = r[4]; p.yawBacklash = r[5] * kDeg;
    p.yawCoulomb = r[6]; p.yawLagMs = r[7]; p.outDelay = static_cast<int>(r[8]); p.gyroHz = r[9];
    p.pitchLoadJ = r[10]; p.pitchRotorJ = r[11]; p.pitchStiff = r[12]; p.pitchStiffDamp = r[13];
    p.pitchBacklash = r[14] * kDeg; p.pitchCoulomb = r[15]; p.pitchLagMs = r[16];
    p.voltScale = r[17]; p.pitchGravity = r[18]; p.yawPitchProduct = r[19];
    p.turretJ = r[20]; p.turretHz = r[21]; p.turretZeta = r[22]; p.turretYawProduct = r[23];
    p.imuMisalign = r[24]; p.chassisHz = r[25];
    return p;
}

inline Row nominalRow() {
    const PlantParams p;
    return {p.yawLoadJ, 0.7, p.yawRotorJ, p.yawStiff, p.yawStiffDamp, p.yawBacklash / kDeg, p.yawCoulomb,
            p.yawLagMs, static_cast<double>(p.outDelay), p.gyroHz, p.pitchLoadJ, p.pitchRotorJ, p.pitchStiff,
            p.pitchStiffDamp, p.pitchBacklash / kDeg, p.pitchCoulomb, p.pitchLagMs, p.voltScale,
            p.pitchGravity, p.yawPitchProduct, p.turretJ, p.turretHz, p.turretZeta, p.turretYawProduct,
            p.imuMisalign, p.chassisHz};
}

// POSE head_pitch as the gimbal powered on, 2026-12-06 bag_2 at 4.75 s: seconds, deg.
// Yaw held 90 deg away from the look point, so the gimbal was on the sticks with its
// boot setpoint of 0; the head settled 1.02 deg nose-down of it. Three later look-point
// holds in the bag settle 1.05-1.12 deg nose-down of the solver's pitch, the same droop.
// The build was that afternoon's nightly (KP 80, KPV 0, chicken mode on, unfiltered).
constexpr double kPowerOnStart = 19.25, kPowerOnTarget = 0;
constexpr double kPowerOnPitch[][2] = {
    {-0.001, 19.17}, {0.009, 18.41}, {0.019, 17.80}, {0.029, 17.18}, {0.050, 15.45}, {0.059, 14.31},
    {0.070, 13.00}, {0.079, 11.69}, {0.089, 10.25}, {0.099, 8.82}, {0.109, 7.41}, {0.119, 5.95},
    {0.130, 4.49}, {0.149, 1.61}, {0.160, 0.48}, {0.169, -0.03}, {0.180, -0.40}, {0.190, -0.46},
    {0.199, -0.20}, {0.210, 0.22}, {0.219, 0.45}, {0.229, 1.00}, {0.250, 1.64}, {0.259, 1.69},
    {0.269, 1.57}, {0.279, 1.34}, {0.289, 1.03}, {0.300, 0.79}, {0.310, 0.64}, {0.319, 0.59},
    {0.330, 0.65}, {0.350, 0.90}, {0.359, 1.05}, {0.369, 1.14}, {0.379, 1.17}, {0.390, 1.14},
    {0.400, 1.09}, {0.409, 1.02}, {0.419, 0.95}, {0.429, 0.92}, {0.450, 0.91}, {0.459, 0.95},
    {0.471, 1.00}, {0.479, 1.05}, {0.489, 1.07}, {0.500, 1.07}, {0.510, 1.03}, {0.519, 1.00},
    {0.529, 0.98}, {0.550, 0.98}, {0.559, 0.99}, {0.569, 1.01}, {0.581, 1.02}, {0.589, 1.03},
    {0.599, 1.03}, {0.609, 1.00}, {0.619, 0.99}, {0.629, 0.99}, {0.650, 0.99}, {0.659, 1.01},
    {0.669, 1.02}, {0.679, 1.04}, {0.689, 1.04}, {0.699, 1.02}};

// RMS difference from that recording, deg, over the ringing after the first crossing;
// the start time is aligned by the best of a few ms, since POSE is sent every 10 ms.
inline double powerOnError(PlantParams p, const LoopConfig& c, double* slewMs = nullptr) {
    p.pitchStart = p.pitchStop = kPowerOnStart * kDeg;
    const Trace t = run(p, c, 0.8, [](double) {
        Drive d;
        d.pitch = kPowerOnTarget * kDeg;
        return d;
    });
    std::size_t crossed = 0;
    while (crossed + 1 < t.size() && t.posePitch[crossed] > 1.02) ++crossed;
    if (slewMs) *slewMs = crossed;
    double best = 1e9;
    for (int shift = -15; shift <= 15; ++shift) {
        double sum = 0;
        int n = 0;
        for (const auto& [s, deg] : kPowerOnPitch) {
            const int i = static_cast<int>(std::lround(s * 1000)) + shift;
            if (s < 0.15 || i < 0 || i >= static_cast<int>(t.size())) continue;
            sum += (t.posePitch[i] - deg) * (t.posePitch[i] - deg);
            ++n;
        }
        best = std::min(best, std::sqrt(sum / n));
    }
    return best;
}

// POSE yaw and pitch, deg, as the sticks handed over to a look point 90 deg away in the
// same bag, 6.93 s: a yaw step, and pitch from 0 to the -5 deg limit (the solver asks for
// -7.7). The slow 5 deg pitch decay afterwards is the tilt filter: turning the head tilts
// its idea of up, by gyro misalignment (fitted here as imuMisalign) or drift.
constexpr double kSlew[][3] = {
    {-0.020, 89.95, 1.03}, {-0.010, 89.95, 0.99}, {-0.000, 90.02, 1.22}, {0.010, 89.61, 0.49},
    {0.020, 87.76, -0.39}, {0.030, 84.92, -1.53}, {0.041, 80.77, -1.81}, {0.050, 76.36, -1.83},
    {0.070, 64.65, -2.60}, {0.080, 57.82, -2.69}, {0.090, 51.00, -2.37}, {0.100, 43.92, -1.84},
    {0.110, 36.68, -1.47}, {0.120, 31.83, -0.63}, {0.130, 27.11, -0.12}, {0.140, 23.46, -0.29},
    {0.150, 19.81, -0.60}, {0.170, 13.40, -0.15}, {0.179, 10.19, 0.20}, {0.190, 7.18, 0.89},
    {0.200, 5.49, 1.55}, {0.210, 4.05, 1.85}, {0.220, 3.10, 1.69}, {0.229, 2.50, 1.43},
    {0.240, 2.10, 1.32}, {0.250, 1.58, 1.26}, {0.270, 0.23, 1.36}, {0.279, -0.51, 1.30},
    {0.290, -1.28, 1.20}, {0.300, -1.86, 1.17}, {0.310, -1.86, 1.36}, {0.320, -1.81, 1.29},
    {0.330, -1.43, 1.14}, {0.339, -1.08, 0.99}, {0.350, -0.33, 0.92}, {0.370, -0.12, 0.92},
    {0.380, -0.16, 0.88}, {0.389, -0.47, 0.98}, {0.399, -0.76, 1.04}, {0.410, -1.19, 0.97},
    {0.420, -1.42, 0.98}, {0.429, -1.27, 0.94}, {0.439, -0.99, 0.81}, {0.450, -0.71, 0.68},
    {0.470, 0.25, 0.56}, {0.480, 0.57, 0.56}, {0.490, 0.78, 0.45}, {0.500, 0.59, 0.52},
    {0.510, 0.53, 0.62}, {0.519, 0.27, 0.66}, {0.530, -0.11, 0.68}, {0.539, -0.33, 0.62},
    {0.550, -0.60, 0.53}, {0.571, -0.55, 0.49}, {0.579, -0.48, 0.37}, {0.590, -0.31, 0.29},
    {0.600, 0.05, 0.30}, {0.610, 0.26, 0.23}, {0.619, 0.50, 0.32}, {0.630, 0.66, 0.38},
    {0.640, 0.77, 0.35}, {0.650, 0.78, 0.32}, {0.670, 0.59, 0.33}, {0.679, 0.37, 0.29},
    {0.690, 0.25, 0.20}, {0.699, 0.14, 0.14}, {0.710, 0.02, 0.13}, {0.719, -0.06, 0.12},
    {0.730, -0.11, 0.11}, {0.739, -0.15, 0.11}, {0.750, -0.18, 0.10}, {0.779, -0.17, 0.08},
    {0.819, -0.08, -0.06}, {0.869, 0.06, -0.14}, {0.909, 0.15, -0.25}, {0.949, 0.19, -0.32},
    {0.999, 0.18, -0.41}, {1.039, 0.20, -0.48}, {1.089, 0.23, -0.55}, {1.129, 0.22, -0.62},
    {1.179, 0.18, -0.71}, {1.219, 0.17, -0.78}, {1.269, 0.18, -0.85}, {1.309, 0.19, -0.93},
    {1.349, 0.21, -0.97}, {1.401, 0.22, -1.10}, {1.439, 0.22, -1.10}, {1.489, 0.21, -1.20},
    {1.529, 0.20, -1.25}, {1.579, 0.19, -1.32}, {1.619, 0.20, -1.35}, {1.669, 0.19, -1.46},};

struct SlewError { double yaw = 0, pitch = 0; };  // RMS, deg
inline SlewError slewError(const PlantParams& p, const LoopConfig& c) {
    constexpr double kStart = 1.0;
    const Trace t = run(p, c, 2.75, [](double s) {
        Drive d;
        d.pitch = 0;
        if (s >= kStart) {
            d.yaw = -89.95 * kDeg;
            d.pitch = -5 * kDeg;
            if (s < kStart + 1.5 * kTick) d.pitchRate = d.pitch / kTick;  // setAngles differentiates
        }
        return d;
    });
    SlewError best{1e9, 1e9};
    for (int shift = -15; shift <= 25; ++shift) {
        double yaw = 0, pitch = 0;
        for (const auto& r : kSlew) {
            const std::size_t i = std::lround((kStart + r[0]) * 1000) + shift;
            yaw += std::pow(t.yaw[i] + 89.95 - r[1], 2);
            pitch += std::pow(t.posePitch[i] - r[2], 2);
        }
        yaw = std::sqrt(yaw / std::size(kSlew));
        if (yaw < best.yaw) best = {yaw, std::sqrt(pitch / std::size(kSlew))};
    }
    return best;
}
// The hopper's load in that bag is unknown, so either may match.
inline bool matchesSlew(const Row& row, bool pitchToo) {
    for (bool light : {false, true}) {
        const SlewError e = slewError(plantFrom(row, light), shaky2026Chicken());
        if (e.yaw < 2.5 && (!pitchToo || e.pitch < 1.2)) return true;
    }
    return false;
}

inline bool within(double x, double low, double high) { return x >= low && x <= high; }

// Yaw at KPV 2.8: 1.4 deg at 10.1-10.7 Hz light, 0.40-0.52 deg near 8 Hz loaded.
// At KPV 1.8 the driver saw it calmer.
inline bool matchesYaw(const Row& row) {
    if (!matchesSlew(row, false)) return false;
    const Shake light = patrolShake(plantFrom(row, true), shaky2026());
    if (!within(light.yaw, 1.0, 1.9) || !within(light.yawPeakHz, 9.3, 11.6)) return false;
    const Shake loaded = patrolShake(plantFrom(row, false), shaky2026());
    if (!within(loaded.yaw, 0.3, 0.7) || !within(loaded.yawPeakHz, 7, 9.8)) return false;
    // The 12-06 bag holds yaw to a few hundredths of a degree when nothing moves it.
    if (patrolShake(plantFrom(row, false), shaky2026(), 0).yaw > 0.05) return false;
    return patrolShake(plantFrom(row, true), nightly2026()).yaw < 0.8 * light.yaw;
}

// Pitch at KPV 2.8 with a loaded hopper: 0.28 deg with chicken mode off and 0.53 deg
// near 8 Hz with it on. Yaw shook 1.3 times harder in that run too, so the contrast is
// not required. With a light hopper pitch follows yaw at 0.28-0.33 of its size, in
// antiphase. The power-on step and the slew must match as well.
inline bool matchesPitch(const Row& row) {
    const PlantParams loaded = plantFrom(row, false);
    // Unpowered, the head stays on its nose-down stop, so friction holds its weight.
    if (-loaded.pitchGravity > loaded.pitchCoulomb + 0.17) return false;
    double slewMs = 0;
    if (powerOnError(loaded, shaky2026Chicken(), &slewMs) > 0.4 || !within(slewMs, 130, 175)) return false;
    if (!matchesSlew(row, true)) return false;
    const Shake off = patrolShake(loaded, shaky2026());
    if (!within(off.pose, 0.17, 0.42)) return false;
    const Shake on = patrolShake(loaded, shaky2026Chicken());
    if (!within(on.pose, 0.25, 0.80) || !within(on.posePeakHz, 7, 9.6)) return false;
    const Trace t = run(plantFrom(row, true), shaky2026(), 9, [](double s) {
        Drive d;
        d.yaw = -0.2 * s;
        d.yawRate = -0.2;
        return d;
    });
    const auto pose = slice(t.posePitch, 4000, 9000), yaw = slice(t.yaw, 4000, 9000);
    double hz = 0;
    bandRms(yaw, 5, 15, &hz);
    std::complex<double> p = 0, y = 0;
    const double pm = mean(pose), ym = mean(yaw);
    for (std::size_t i = 0; i < yaw.size(); i += 5) {
        const double w = 0.5 - 0.5 * std::cos(2 * kPi * i / yaw.size());
        const auto e = std::polar(w, -2 * kPi * hz * i * kTick);
        p += (pose[i] - pm) * e;
        y += (yaw[i] - ym) * e;
    }
    return within(std::abs(p / y), 0.15, 0.5) && std::abs(std::arg(p / y)) > 110 * kDeg;
}
}  // namespace control_sim
