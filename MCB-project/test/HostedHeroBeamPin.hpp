// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// test_hosted_cpp.sh force-includes this: the hosted board has no beam-break pin.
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
