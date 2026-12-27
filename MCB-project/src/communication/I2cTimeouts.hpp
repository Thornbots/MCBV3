// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

namespace communication {

// Healthy sentry Pico reads complete about 260 ms apart, 280 ms at worst
// (2026-10-26). A shorter deadline aborts every read; see the README's
// "Aim and navigation odometry" section.
inline constexpr uint32_t PICO_READ_TIMEOUT_MS = 400;

// The sentry encoder queues behind the Pico on I2C2, and its timeout resets the
// whole bus, so it must wait as long. Other robots poll only the encoder.
#if defined(SENTRY)
inline constexpr uint32_t ENCODER_READ_TIMEOUT_MS = PICO_READ_TIMEOUT_MS;
#else
inline constexpr uint32_t ENCODER_READ_TIMEOUT_MS = 10;
#endif

}  // namespace communication
