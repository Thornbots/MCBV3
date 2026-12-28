// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// The hosted board has no beam-break pin. test_hosted_cpp.sh force-includes this so
// the hero's unchanged sources compile; the beam always reads unbroken.
#pragma once
#include "tap/board/board.hpp"

namespace modm::platform {
struct Gpio {
    enum class InputType { Floating };
};
}
namespace Board {
struct DigitalInPinB12 {
    static void configure(modm::platform::Gpio::InputType) {}
    static bool read() { return true; }
};
}
