// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cstdint>

namespace src {
class MuzzleSpeedTrim {
public:
    struct Config {
        float targetMps;
        float minScale, maxScale;
        float alpha;
        float minValidMps, maxValidMps;
    };
    explicit MuzzleSpeedTrim(const Config& config) : c(config) {}

    bool observe(uint32_t stampMs, float speedMps) {
        if (stampMs == 0 || (seen && stampMs == lastStamp)) return false;
        seen = true;
        lastStamp = stampMs;
        if (!(speedMps >= c.minValidMps && speedMps <= c.maxValidMps)) return false;
        const float perScale = speedMps / scale_;
        perScaleMps = shots ? perScaleMps + c.alpha * (perScale - perScaleMps) : perScale;
        ++shots;
        scale_ = std::clamp(c.targetMps / perScaleMps, c.minScale, c.maxScale);
        return true;
    }
    float scale() const { return scale_; }
    float predictedMps() const { return shots ? perScaleMps * scale_ : c.targetMps; }
    uint32_t shotsSeen() const { return shots; }

private:
    Config c;
    float scale_ = 1.0f, perScaleMps = 0;
    uint32_t lastStamp = 0, shots = 0;
    bool seen = false;
};
}  // namespace src
