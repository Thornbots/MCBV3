// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>

namespace control_sim {
// The firmware's BaseTilt until 2026-12-26, which the recordings in RobotData.hpp ran
// (with no low-pass before #175). Only for replaying them: it mistakes head turns for tilt.
class RecordedTilt {
public:
    RecordedTilt(const float (&forward)[3], float pitchUpSign, float tauS, float holdCutoffHz)
        : f{forward[0], forward[1], forward[2]}, sign(pitchUpSign), tau(tauS),
          holdTau(1.0f / (2.0f * 3.14159265f * holdCutoffHz)) {}

    void update(float gx, float gy, float gz, float dt) {
        const float u0 = up[0], u1 = up[1], u2 = up[2];
        up[0] -= (gy * u2 - gz * u1) * dt;
        up[1] -= (gz * u0 - gx * u2) * dt;
        up[2] -= (gx * u1 - gy * u0) * dt;
        const float n = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
        for (float& c : up) c /= n;
        const float tilt =
            sign * std::asin(std::clamp(up[0] * f[0] + up[1] * f[1] + up[2] * f[2], -1.0f, 1.0f));
        if (!started) {
            mean = tilt;
            started = true;
        }
        mean += (tilt - mean) * dt / tau;
        const float next = tilt - mean;
        rate = (next - angle) / dt;
        angle = next;
        holdRate = (angle - holdAngle) / (holdTau + dt);
        holdAngle += holdRate * dt;
    }

    float angle = 0;  // pitch-encoder sense, rad
    float rate = 0;   // rad/s
    float holdAngle = 0;  // angle, low-passed at holdCutoffHz
    float holdRate = 0;   // its rate, so feed-forward is band-limited too

private:
    float f[3];
    float sign, tau, holdTau;
    float up[3] = {0, 0, 1};
    float mean = 0;
    bool started = false;
};
}  // namespace control_sim
