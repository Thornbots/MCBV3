/*
 * Copyright (c) 2020-2021 Advanced Robotics at the University of Washington <robomstr@uw.edu>
 *
 * This file is part of Taproot.
 *
 * Taproot is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Taproot is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Taproot.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Written by: Alex Stedman of RHIT Thornbots
 */

#ifndef TRIGGER_HPP
#define TRIGGER_HPP

#include <functional>
#include <vector>
#include "tap/drivers.hpp"
#include "tap/communication/serial/remote.hpp"
#include "tap/control/command.hpp"
#include "tap/control/command_scheduler.hpp"

namespace tap
{
namespace control
{

enum class MouseButton
{
    LEFT,
    RIGHT
};

enum class MouseScrollDirection
{
    UP,
    DOWN
};

using namespace tap::communication::serial;

class Trigger 
{
public:

    Trigger(Drivers* drivers, std::function<bool()> condition);

    Trigger(Drivers* drivers, Remote::Key key);

    Trigger(Drivers* drivers, Remote::Switch sw, Remote::SwitchState state);

    Trigger(Drivers* drivers, Remote::Channel channel, float value);

    Trigger(Drivers* drivers, MouseButton button);

    Trigger(Drivers* drivers, MouseScrollDirection direction);

    Trigger operator&(std::function<bool()> trigger);
    Trigger operator|(std::function<bool()> trigger);
    Trigger operator!();
    Trigger operator^(std::function<bool()> trigger);

    operator std::function<bool()>() { return m_condition; }

    Trigger* onFalse(Command* command) { return schedule(command, &m_onFalseCommands); }

    Trigger* onTrue(Command* command) { return schedule(command, &m_onTrueCommands); }

    Trigger* toggleOnFalse(Command* command) { return schedule(command, &m_toggleOnFalseCommands); }

    Trigger* toggleOnTrue(Command* command) { return schedule(command, &m_toggleOnTrueCommands); }

    Trigger* whileFalse(Command* command) { return schedule(command, &m_whileFalseCommands); }

    Trigger* whileTrue(Command* command) { return schedule(command, &m_whileTrueCommands); }

    bool getAsBoolean() { return m_condition();}

    void update();

private:
    std::function<bool()> m_condition;

    std::vector<Command*> m_onFalseCommands;
    std::vector<Command*> m_onTrueCommands;
    std::vector<Command*> m_toggleOnFalseCommands;
    std::vector<Command*> m_toggleOnTrueCommands;
    std::vector<Command*> m_whileFalseCommands;
    std::vector<Command*> m_whileTrueCommands;

    Drivers* m_drivers;
    bool m_lastValue;
    bool m_toggleState;

    Trigger* schedule(Command* command, std::vector<Command*>* commands);

    void safeSchedule(std::vector<Command*> commands);

    void safeCancel(std::vector<Command*> commands);
};

}  // namespace control
}  // namespace tap

#endif  // TRIGGER_HPP
