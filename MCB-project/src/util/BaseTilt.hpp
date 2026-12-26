// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>

struct BaseTiltTuning {
    float tauS;     // a held tilt, gyro bias and drift fade into the encoder frame over this
    float holdHz;   // low-pass on the tilt chicken mode holds against
    float holdMax;  // rad, the most it corrects
};

// Barrel tilt from a yaw-link gyro: world up is propagated in IMU axes (u' = -w x u),
// leaks back to vertical, and is projected on the zero-pitch barrel direction. Turning
// the head must not look like tilt, so it learns how far the gyro sits off the yaw axis.
// Frozen or non-finite readings count as no motion: the tilt fades out. README.md#base-tilt.
class BaseTilt {
public:
    BaseTilt(const float (&forward)[3], float pitchUpSign, const BaseTiltTuning& tuning)
        : f{forward[0], forward[1], forward[2]}, sign(pitchUpSign), t(tuning) {}

    void update(float gx, float gy, float gz, float dt) {
        if (!isLive(gx, gy, gz, dt)) gx = gy = gz = 0;
        removeYawLeak(gx, gy, gz, dt);
        const float u0 = up[0], u1 = up[1], u2 = up[2];
        up[0] -= (gy * u2 - gz * u1 + u0 / t.tauS) * dt;
        up[1] -= (gz * u0 - gx * u2 + u1 / t.tauS) * dt;
        up[2] -= (gx * u1 - gy * u0) * dt;
        const float n = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
        for (float& c : up) c /= n;
        const float next =
            sign * std::asin(std::clamp(up[0] * f[0] + up[1] * f[1] + up[2] * f[2], -1.0f, 1.0f));
        rate = (next - angle) / dt;
        angle = next;
        const float target = std::clamp(angle, -t.holdMax, t.holdMax);
        holdRate = (target - holdAngle) / (1.0f / (2.0f * 3.14159265f * t.holdHz) + dt);
        holdAngle += holdRate * dt;
    }

    float angle = 0;      // pitch-encoder sense, rad
    float rate = 0;       // rad/s
    float holdAngle = 0;  // angle, limited and low-passed for the pitch loop
    float holdRate = 0;   // its rate, for feed-forward
    bool live = false;    // the last reading was finite and still changing

private:
    // A working gyro's noise changes some axis every few ms.
    bool isLive(float gx, float gy, float gz, float dt) {
        const bool finite = std::isfinite(gx) && std::isfinite(gy) && std::isfinite(gz);
        const bool same = gx == last[0] && gy == last[1] && gz == last[2];
        frozenS = same ? frozenS + dt : 0;
        last[0] = gx; last[1] = gy; last[2] = gz;
        return live = finite && frozenS < kFrozenS;
    }
    // Least squares of the tilt axes on the yaw rate, weighted towards recent fast turns.
    // Real rocking is not proportional to yaw rate, so it averages out.
    void removeYawLeak(float& gx, float& gy, float gz, float dt) {
        const float turn = gz * gz * dt, keep = 1 - std::min(1.0f, turn / kMemory);
        turned = turned * keep + turn;
        sumX = sumX * keep + gx * gz * dt;
        sumY = sumY * keep + gy * gz * dt;
        gx -= std::clamp(sumX / (turned + kPrior), -kLeakMax, kLeakMax) * gz;
        gy -= std::clamp(sumY / (turned + kPrior), -kLeakMax, kLeakMax) * gz;
    }

    static constexpr float kFrozenS = 0.05f;
    // rad^2/s; a brisk 90 deg turn adds about 10.
    static constexpr float kMemory = 200, kPrior = 1;
    static constexpr float kLeakMax = 0.2f;  // rad, about 11 deg of misalignment
    float f[3];
    float sign;
    BaseTiltTuning t;
    float up[3] = {0, 0, 1};
    float last[3] = {0, 0, 0}, frozenS = 0;
    float turned = 0, sumX = 0, sumY = 0;
};
