// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

namespace communication {

// A healthy sentry Pico read takes up to 280 ms; a shorter deadline aborts every read.
inline constexpr uint32_t PICO_READ_TIMEOUT_MS = 400;

// The encoder shares I2C2 with the Pico and its timeout resets the bus, so it must wait as long.
#if defined(SENTRY)
inline constexpr uint32_t ENCODER_READ_TIMEOUT_MS = PICO_READ_TIMEOUT_MS;
#else
inline constexpr uint32_t ENCODER_READ_TIMEOUT_MS = 10;
#endif

}  // namespace communication
