// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

#include "tap/architecture/clock.hpp"

namespace commands {

struct SawtoothSpinConfig {
    bool enabled = false;
    uint32_t cycleTimeMs = 0;
    float minSpeedRadS = 0.0f;
    float maxSpeedRadS = 0.0f;
};

class SawtoothSpin {
public:
    explicit SawtoothSpin(SawtoothSpinConfig config) : config(config) {}

    void reset() { startMs.reset(); }

    float speed(float fixedSpeed) {
        if (!config.enabled || config.cycleTimeMs == 0) return fixedSpeed;

        const uint32_t nowMs = tap::arch::clock::getTimeMilliseconds();
        if (!startMs) startMs = nowMs;
        const uint32_t elapsedMs = nowMs - *startMs;
        const float phase = static_cast<float>(elapsedMs % config.cycleTimeMs) / config.cycleTimeMs;
        const float magnitude = config.minSpeedRadS + phase * (config.maxSpeedRadS - config.minSpeedRadS);
        return std::copysign(magnitude, fixedSpeed);
    }

private:
    SawtoothSpinConfig config;
    std::optional<uint32_t> startMs;
};

}  // namespace commands
