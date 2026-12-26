// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <string>
#include <utility>
#include <vector>
#include "GimbalLoop.hpp"

// Tunings the control sim compares, written out so a later gain change cannot move them.
namespace control_sim {
inline LoopConfig tuned(float yawKp, float yawKpv, float pitchKp, float pitchKpv, bool chicken, float holdHz) {
    LoopConfig c;
    c.yaw.kp = yawKp; c.yaw.kpv = yawKpv; c.yaw.kiv = 0.02f; c.yaw.j = 0.04f;
    c.yaw.twistDamping = 0;
    c.pitch.kp = pitchKp; c.pitch.kpv = pitchKpv; c.pitch.kiv = 0; c.pitch.kstatic = 0.05f; c.pitch.kf = 0.16f;
    c.holdsWorld = chicken;
    c.recordedTiltHz = holdHz;
    return c;
}
constexpr float kUnfiltered = 1e6f;
// The firmware that shook on 2026-12-13, chicken mode off (#163) and on (a8d9290).
inline LoopConfig shaky2026() { return tuned(13, 2.8f, 80, 0, false, kUnfiltered); }
inline LoopConfig shaky2026Chicken() { return tuned(13, 2.8f, 80, 0, true, kUnfiltered); }
// Nightly on 2026-12-25 (#167, #175), and with its 3 Hz chicken mode turned on.
inline LoopConfig nightly2026() { return tuned(13, 1.8f, 80, 0, false, kUnfiltered); }
inline LoopConfig nightly2026Chicken() { return tuned(13, 1.8f, 80, 0, true, 3); }

inline std::vector<std::pair<std::string, LoopConfig>> reportConfigs() {
    return {{"2026-12-13 gains, chicken off", shaky2026()},
            {"2026-12-13 gains, chicken on", shaky2026Chicken()},
            {"2026-12-25 nightly, chicken off", nightly2026()},
            {"2026-12-25 nightly, 3 Hz chicken on", nightly2026Chicken()},
            {"shipped", LoopConfig{}}};
}
}  // namespace control_sim
