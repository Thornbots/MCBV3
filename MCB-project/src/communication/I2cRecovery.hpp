// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>
#include <utility>

namespace communication {

// Rate-limits I2C bus reinitialization so a persistently shorted or pulled-low
// bus cannot trigger 9-clock GPIO recovery on every main-loop iteration.
template <class I2cMaster, uint32_t CooldownMs = 20>
class I2cRecoveryGate {
public:
    template <typename ReinitFn>
    bool poll(uint32_t nowMs, ReinitFn&& reinit) {
        if (!I2cMaster::needsReinit) return false;
        if (hasAttempted && static_cast<uint32_t>(nowMs - lastAttemptMs) < CooldownMs) {
            return false;
        }
        hasAttempted = true;
        lastAttemptMs = nowMs;
        std::forward<ReinitFn>(reinit)();
        return true;
    }

    template <typename ReinitFn, typename EncoderFn, typename OdomFn>
    void refresh(uint32_t nowMs, ReinitFn&& reinit, EncoderFn&& runEncoder, OdomFn&& runOdom) {
        poll(nowMs, std::forward<ReinitFn>(reinit));
        if (I2cMaster::needsReinit) {
            return;
        }
        std::forward<EncoderFn>(runEncoder)();
        if (I2cMaster::needsReinit) {
            return;
        }
        std::forward<OdomFn>(runOdom)();
    }

private:
    uint32_t lastAttemptMs = 0;
    bool hasAttempted = false;
};

}  // namespace communication
