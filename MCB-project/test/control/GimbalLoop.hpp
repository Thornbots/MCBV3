// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#ifndef PI
#define PI 3.14159265358979f  // GimbalSubsystemConstants.hpp takes it from CMSIS
#endif
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>
#include "GimbalPlant.hpp"
#include "RecordedTilt.hpp"
#include "subsystems/gimbal/GimbalSubsystemConstants.hpp"
#include "subsystems/gimbal/controllers/PitchController.hpp"
#include "subsystems/gimbal/controllers/YawController.hpp"
#include "util/BaseTilt.hpp"

// The firmware's sentry gimbal loop around GimbalPlant. The controllers and BaseTilt
// are the shipped sources; this file repeats only GimbalSubsystem's wiring, and
// GimbalLoopWiringTest checks that against the real GimbalSubsystem.
namespace control_sim {

struct LoopConfig {
    subsystems::YawTuning yaw{};
    subsystems::PitchTuning pitch{};
    bool holdsWorld = PITCH_HOLDS_WORLD;  // chicken mode
    BaseTiltTuning tilt = BASE_TILT;
    float recordedTiltHz = 0;             // if set, RecordedTilt with this low-pass instead
};

// Setpoint and disturbances for one tick.
struct Drive {
    double pitch = 0.05, pitchRate = 0;  // world, down positive (PATROL_PITCH)
    double yaw = 0, yawRate = 0;
    double chassisRate = 0, baseMoment = 0, recoil = 0, yawRecoil = 0;
    double yawInject = 0, pitchInject = 0;  // counts added at the motor, for margins
};

class GimbalFirmware {
public:
    explicit GimbalFirmware(const LoopConfig& config)
        : c(config), yaw(config.yaw), pitch(config.pitch),
          tilt(IMU_BARREL_FORWARD, PITCH_UP_SIGN, config.tilt),
          recorded(IMU_BARREL_FORWARD, PITCH_UP_SIGN, config.tilt.tauS, config.recordedTiltHz) {}

    // One scheduler tick: refresh() sends the last tick's result, then the command runs.
    void tick(const Feedback& f, const Imu& imu, const Drive& drive) {
        c.recordedTiltHz > 0 ? advance(recorded, imu, drive, f) : advance(tilt, imu, drive, f);
    }

    int yawOut = 0, pitchOut = 0;
    double posePitch = 0;  // what POSE reports as head_pitch

private:
    template <typename Tilt>
    void advance(Tilt& base, const Imu& imu, const Drive& drive, const Feedback& f) {
        constexpr float kRpm = 2 * PI / 60;
        base.update(imu.gx, imu.gy, imu.gz, dt);
        const float yawRate = imu.gz;
        const float chassisRate = yawRate - static_cast<float>(f.yawRpm) * kRpm / YAW_TOTAL_RATIO;
        yawOut = nextYaw;
        pitchOut = nextPitch;

        const float holdTilt = c.holdsWorld ? base.holdAngle : 0;
        const float holdRate = c.holdsWorld ? base.holdRate : 0;
        const float target = std::clamp(static_cast<float>(drive.pitch) - holdTilt,
                                        -MAX_PITCH_DOWN, MAX_PITCH_UP);
        float rate = static_cast<float>(drive.pitchRate) - holdRate;
        if ((target >= MAX_PITCH_UP && rate > 0) || (target <= -MAX_PITCH_DOWN && rate < 0)) rate = 0;
        nextPitch = static_cast<int>(1000 * pitch.calculateWithRate(
            f.pitchEncoder, static_cast<float>(f.pitchRpm) * kRpm / PITCH_RATIO, target, rate, dt));
        nextYaw = static_cast<int>(1000 * yaw.calculate(
            imu.yaw, yawRate, chassisRate, drive.yaw, drive.yawRate, dt));
        posePitch = static_cast<float>(f.pitchEncoder) + base.angle;
    }

    LoopConfig c;
    subsystems::YawController yaw;
    subsystems::PitchController pitch;
    BaseTilt tilt;
    RecordedTilt recorded;
    int nextYaw = 0, nextPitch = 0;
};

struct Trace {
    std::vector<double> yaw, pitch, posePitch, turret;     // world, deg
    std::vector<double> yawError, pitchError;              // setpoint - world, deg
    std::vector<double> yawAmps, pitchVolts;               // commanded
    std::vector<double> yawCommand, pitchCommand;          // controller output, counts
    std::size_t size() const { return yaw.size(); }
};

using Scenario = std::function<Drive(double seconds)>;

inline Trace run(const PlantParams& params, const LoopConfig& config, double seconds,
                 const Scenario& scenario) {
    GimbalPlant plant(params);
    GimbalFirmware firmware(config);
    Trace out;
    const int ticks = static_cast<int>(std::lround(seconds / kTick));
    for (int n = 0; n < ticks; ++n) {
        const Drive d = scenario(n * kTick);
        firmware.tick(plant.feedback(), plant.imu(), d);
        plant.step(firmware.yawOut + d.yawInject, firmware.pitchOut + d.pitchInject, d.chassisRate,
                   d.baseMoment, d.recoil, d.yawRecoil);
        out.yaw.push_back(plant.worldYaw() / kDeg);
        out.pitch.push_back(plant.worldPitch() / kDeg);
        out.posePitch.push_back(firmware.posePitch / kDeg);
        out.turret.push_back(plant.turretTilt() / kDeg);
        out.yawError.push_back((d.yaw - plant.worldYaw()) / kDeg);
        out.pitchError.push_back((d.pitch - plant.worldPitch()) / kDeg);
        out.yawAmps.push_back(firmware.yawOut / 819.2);
        out.pitchVolts.push_back(firmware.pitchOut / 1000.0);
        out.yawCommand.push_back(firmware.yawOut);
        out.pitchCommand.push_back(firmware.pitchOut);
    }
    return out;
}
}  // namespace control_sim
