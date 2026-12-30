#pragma once
#include "tap/control/command_mapper.hpp"
#include "tap/control/hold_command_mapping.hpp"
#include "tap/control/hold_repeat_command_mapping.hpp"
#include "tap/control/press_command_mapping.hpp"
#include "tap/control/toggle_command_mapping.hpp"

#include "drivers.hpp"

using namespace tap::control;
using namespace tap::communication::serial;

namespace robots
{
class ControlInterface
{
public:

    ControlInterface() {}
    virtual void initialize() {}
    virtual void update() {}
    virtual void updateMapping() {}
    virtual void stopForImuRecal() {}
    virtual void resumeAfterImuRecal() {}
};


}

#if defined(HERO)
#include "robots/hero/HeroControl.hpp"
using RobotControl = robots::HeroControl;

#elif defined(SENTRY)
#include "robots/sentry/SentryControl.hpp"
using RobotControl = robots::SentryControl;

#elif defined(INFANTRY)
#include "robots/infantry/InfantryControl.hpp"
using RobotControl = robots::InfantryControl;

#elif defined(ENGINEER)
#include "robots/infantry/InfantryControl.hpp"
using RobotControl = robots::InfantryControl;

#else
#error "Select HERO, SENTRY, INFANTRY, or ENGINEER."
#endif
