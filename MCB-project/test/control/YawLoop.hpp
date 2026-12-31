// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#ifndef PI
#define PI 3.14159265358979f  // GimbalSubsystemConstants.hpp takes it from CMSIS
#endif
#include "subsystems/gimbal/GimbalSubsystemConstants.hpp"
#include "subsystems/gimbal/controllers/YawController.hpp"

// Copies GimbalSubsystem's yaw wiring; GimbalReconnectTest checks it on each robot.
namespace control_sim {
class YawLoop {
public:
    explicit YawLoop(const subsystems::YawTuning& tuning = {}, bool keepsSpeed = YAW_RECONNECT_KEEPS_SPEED)
        : controller(tuning), keepsSpeed(keepsSpeed) {}

    // refresh() sends the last tick's result, then the command runs.
    void tick(float rotorRpm, float yaw, float yawRate, float target, float targetRate, bool online = true) {
        constexpr float kRpm = 2 * PI / 60;
        const float chassisRate = yawRate - rotorRpm * kRpm / YAW_TOTAL_RATIO;
        if (!online || wasOffline) {
            controller.clearBuildup(keepsSpeed ? yawRate : 0);
            next = 0;
        }
        wasOffline = !online;
        out = next;
        next = static_cast<int>(1000 * controller.calculate(yaw, yawRate, chassisRate, target, targetRate, dt));
    }

    int out = 0;

private:
    subsystems::YawController controller;
    bool keepsSpeed;
    bool wasOffline = true;
    int next = 0;
};
}  // namespace control_sim
