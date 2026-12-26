// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "SentryParameters.hpp"

// Sentry gimbal on a rocking, spinning chassis, for closed-loop tests of the real
// controllers. Pitch is down-positive like the encoder, yaw counterclockwise.
// README.md#control-sim says which numbers are measured, from CAD or fitted.
namespace control_sim {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180;
constexpr double kTick = 0.001;  // firmware control period

struct PlantParams {
    // Yaw: M3508 current drive, geared to the yaw link (firmware motor constants).
    double yawLoadJ = sentry::kYawInertia, yawRotorJ = 0.012;  // kg m^2 at the yaw axis
    double yawStiff = 400, yawStiffDamp = 0.6;   // drive compliance, N m/rad
    double yawBacklash = 0.5 * kDeg;             // total gap at the yaw axis
    double yawViscous = 0.12, yawCoulomb = 0.15;
    double yawLagMs = 1.0;                       // C620 current loop
    // Pitch: GM6020 voltage drive, 3:1.
    double pitchLoadJ = sentry::kPitchInertia, pitchRotorJ = 0.0025;
    double pitchStiff = 150, pitchStiffDamp = 0.15;
    double pitchBacklash = 0.1 * kDeg;
    double pitchCoulomb = 0.10, pitchViscous = 0.0;
    double pitchLagMs = 1.5;      // winding and driver
    double voltScale = 0.96;      // V per 1000 counts (24 V / 25000)
    double pitchGravity = sentry::kPitchGravity;   // N m nose-down at zero pitch
    // Integral of y z dm of the pitching mass: yaw acceleration pushes pitch.
    double yawPitchProduct = sentry::kPitchYawProduct;
    // Yaw link flexing on the chassis, chassis rocking on its suspension.
    double turretJ = 0.06, turretHz = 12, turretZeta = 0.05;
    double chassisJ = 0.5, chassisHz = 3.0, chassisZeta = 0.3;
    double turretYawProduct = 0.004;
    // Sensors and loop delay.
    double gyroNoise = 0.0035;    // rad/s RMS per sample (0.014 deg/s/rtHz, 116 Hz)
    double gyroHz = 116;
    double imuMisalign = 0.0;     // rad of yaw rate leaking into the pitch gyro
    int canDelay = 1;             // extra ticks from encoder sample to firmware
    int outDelay = 0;             // extra ticks from CAN send to motor output
    // Rotation from true yaw-link axes to what the firmware is told; 0 is correct,
    // pi reverses the tilt sign and +-pi/2 swaps pitch with roll.
    double imuMountError = 0;
    // Joint angle at power-on and the nose-down stop, rad.
    double pitchStart = 0, pitchStop = 0.35;
    // Drops backlash, friction, noise and quantisation, for loop margins.
    bool linear = false;
};

// Deterministic on every standard library, unlike std::normal_distribution.
class Noise {
public:
    double operator()() {
        double sum = 0;
        for (int i = 0; i < 12; ++i) {
            state = state * 6364136223846793005ULL + 1442695040888963407ULL;
            sum += static_cast<double>(state >> 40) / 16777216.0;
        }
        return sum - 6;
    }

private:
    uint64_t state = 0x853c49e6748fea9bULL;
};

struct Feedback {
    double yawEncoder = 0, yawRpm = 0;      // output-shaft rad, rotor rpm
    double pitchEncoder = 0, pitchRpm = 0;  // joint rad, rotor rpm
};
struct Imu {
    double gx = 0, gy = 0, gz = 0, yaw = 0;
};

class GimbalPlant {
public:
    static constexpr double kYawTorque = 0.4414 * 2.25;     // N m/A at the yaw axis, 54:24
    static constexpr double kYawBackEmf = 0.4538 * 2.25;    // V s/rad
    static constexpr double kYawOhm = 0.5592;
    static constexpr double kYawRatio = 32319.0 / 748.0;
    static constexpr double kPitchTorque = 0.741 * 3.0;
    static constexpr double kPitchBackEmf = 0.716 * 3.0;
    static constexpr double kPitchOhm = 8.705;
    static constexpr double kPitchRatio = 3.0;

    explicit GimbalPlant(const PlantParams& params) : p(params) {
        if (p.linear) p.yawBacklash = p.pitchBacklash = p.yawCoulomb = p.pitchCoulomb = p.gyroNoise = 0;
        pitchRotor = pitchLoad = p.pitchStart;
        sample();
        history.fill(history[0]);
    }

    // Counts are what the firmware sends on CAN. chassisRate is the chassis yaw rate;
    // baseMoment tilts the chassis (N m, nose-down in the barrel's plane); the
    // recoil torques act on the head.
    void step(double yawCounts, double pitchCounts, double chassisRate, double baseMoment,
              double recoil = 0, double yawRecoil = 0) {
        yawOut[0] = yawCounts;
        pitchOut[0] = pitchCounts;
        const double yawAmps = std::clamp(yawOut[p.outDelay] / 819.2, -20.0, 20.0);
        const double pitchVolts =
            std::clamp(pitchOut[p.outDelay] / 1000.0 * p.voltScale, -24.0, 24.0);
        for (int i = p.outDelay; i > 0; --i) {
            yawOut[i] = yawOut[i - 1];
            pitchOut[i] = pitchOut[i - 1];
        }
        constexpr int kSub = 20;
        for (int i = 0; i < kSub; ++i)
            integrate(yawAmps, pitchVolts, chassisRate, baseMoment, recoil, yawRecoil, kTick / kSub);
        sample();
    }

    // Encoder feedback as the firmware parses it now.
    Feedback feedback() const { return history[p.canDelay]; }
    Imu imu() const { return imuNow; }

    double worldPitch() const { return pitchLoad; }
    double worldPitchRate() const { return pitchLoadRate; }
    double worldYaw() const { return yawLoad; }
    double worldYawRate() const { return yawLoadRate; }
    double jointPitch() const { return pitchLoad - turret; }
    double turretTilt() const { return turret; }
    double yawAmpsNow() const { return yawCurrent; }
    PlantParams p;

private:
    static double gap(double x, double width) {
        const double half = width / 2;
        return x > half ? x - half : (x < -half ? x + half : 0);
    }
    // Elastic-plastic Coulomb friction: sticks, then slides at `limit`.
    static double friction(double& bristle, double rate, double limit, double h) {
        if (limit <= 0) return 0;
        constexpr double kStretch = 5e-4;  // rad before sliding
        bristle = std::clamp(bristle + rate * h, -kStretch, kStretch);
        return limit * bristle / kStretch;
    }

    void integrate(double yawAmps, double pitchVolts, double chassisRate, double moment,
                   double recoil, double yawRecoil, double h) {
        // Yaw. The rotor moves against the chassis; the load is the yaw link in the world.
        chassisYaw += chassisRate * h;
        const double rel = yawRotorRate - chassisRate;
        const double headroom = (24.0 - std::copysign(1.0, yawAmps) * kYawBackEmf * rel) / kYawOhm;
        const double drive = std::copysign(std::min(std::abs(yawAmps), std::max(headroom, 0.0)), yawAmps);
        yawCurrent += (drive - yawCurrent) * std::min(1.0, h / (p.yawLagMs * 1e-3));
        const double yawWind = gap(yawRotor - yawLoad, p.yawBacklash);
        const double yawSpring = yawWind * p.yawStiff +
            (yawWind != 0 ? p.yawStiffDamp * (yawRotorRate - yawLoadRate) : 0);
        const double yawFriction = friction(yawBristle, rel, p.yawCoulomb, h) + p.yawViscous * rel;
        const double yawAccel = (yawSpring + yawRecoil) / p.yawLoadJ;
        yawRotorRate += (kYawTorque * yawCurrent - yawFriction - yawSpring) / p.yawRotorJ * h;
        yawLoadRate += yawAccel * h;
        yawRotor += yawRotorRate * h;
        yawLoad += yawLoadRate * h;

        // Pitch, chained chassis -> yaw link -> head.
        const double joint = pitchRotorRate - turretRate;
        pitchCurrent += ((pitchVolts - kPitchBackEmf * joint) / kPitchOhm - pitchCurrent) *
                        std::min(1.0, h / (p.pitchLagMs * 1e-3));
        const double motor = kPitchTorque * pitchCurrent -
            friction(pitchBristle, joint, p.pitchCoulomb, h) - p.pitchViscous * joint;
        const double wind = gap(pitchRotor - pitchLoad, p.pitchBacklash);
        const double belt = wind * p.pitchStiff +
            (wind != 0 ? p.pitchStiffDamp * (pitchRotorRate - pitchLoadRate) : 0);
        const double wt = 2 * kPi * p.turretHz, wc = 2 * kPi * p.chassisHz;
        const double flex = p.turretJ * (wt * wt * (turret - chassis) +
                                         2 * p.turretZeta * wt * (turretRate - chassisTiltRate));
        const double turretAccel = (-flex - motor + p.turretYawProduct * yawAccel) / p.turretJ;
        const double chassisAccel = (flex + moment) / p.chassisJ - wc * wc * chassis -
                                    2 * p.chassisZeta * wc * chassisTiltRate;
        pitchRotorRate += (motor - belt) / p.pitchRotorJ * h;
        pitchLoadRate += (belt + p.yawPitchProduct * yawAccel + p.pitchGravity + recoil) /
                         p.pitchLoadJ * h;
        turretRate += turretAccel * h;
        chassisTiltRate += chassisAccel * h;
        pitchRotor += pitchRotorRate * h;
        pitchLoad += pitchLoadRate * h;
        turret += turretRate * h;
        if (pitchLoad - turret > p.pitchStop) {
            pitchLoad = turret + p.pitchStop;
            pitchLoadRate = std::min(pitchLoadRate, turretRate);
        }
        chassis += chassisTiltRate * h;

        const double a = 1 - std::exp(-2 * kPi * p.gyroHz * h);
        gyroPitch += (turretRate + p.imuMisalign * yawLoadRate - gyroPitch) * a;
        gyroYaw += (yawLoadRate - gyroYaw) * a;
    }

    void sample() {
        const auto quantise = [this](double x, double q) { return p.linear ? x : std::floor(x / q) * q; };
        const auto nearest = [this](double x, double q) { return p.linear ? x : std::round(x / q) * q; };
        for (std::size_t i = history.size() - 1; i > 0; --i) history[i] = history[i - 1];
        Feedback& f = history[0];
        const double yawStep = 2 * kPi / 8192 / kYawRatio, pitchStep = 2 * kPi / 8192 / kPitchRatio;
        f.yawEncoder = quantise(yawRotor - chassisYaw, yawStep);
        f.yawRpm = nearest((yawRotorRate - lastChassisRate()) * kYawRatio * 30 / kPi, 1);
        f.pitchEncoder = quantise(pitchRotor - turret, pitchStep);
        f.pitchRpm = nearest((pitchRotorRate - turretRate) * kPitchRatio * 30 / kPi, 1);
        // main.cpp integrates the previous gyro sample before reading the next.
        imuNow.yaw += imuNow.gz * kTick;
        constexpr double kLsb = 2000.0 / 32767.0 * kDeg;
        const double roll = nearest(p.gyroNoise * noise(), kLsb);
        const double pitch = nearest(gyroPitch + p.gyroNoise * noise(), kLsb);
        imuNow.gx = std::cos(p.imuMountError) * roll - std::sin(p.imuMountError) * pitch;
        imuNow.gy = std::sin(p.imuMountError) * roll + std::cos(p.imuMountError) * pitch;
        imuNow.gz = nearest(gyroYaw + p.gyroNoise * noise(), kLsb);
    }
    double lastChassisRate() {
        const double rate = (chassisYaw - previousChassisYaw) / kTick;
        previousChassisYaw = chassisYaw;
        return rate;
    }

    double chassisYaw = 0, previousChassisYaw = 0;
    double yawRotor = 0, yawRotorRate = 0, yawLoad = 0, yawLoadRate = 0, yawCurrent = 0;
    double pitchRotor = 0, pitchRotorRate = 0, pitchLoad = 0, pitchLoadRate = 0, pitchCurrent = 0;
    double turret = 0, turretRate = 0, chassis = 0, chassisTiltRate = 0;
    double yawBristle = 0, pitchBristle = 0;
    double gyroPitch = 0, gyroYaw = 0;
    std::array<double, 16> yawOut{}, pitchOut{};
    std::array<Feedback, 16> history{};
    Imu imuNow;
    Noise noise;
};
}  // namespace control_sim
