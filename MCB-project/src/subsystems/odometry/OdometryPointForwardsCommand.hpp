#pragma once

#include "tap/communication/serial/remote.hpp"
#include "tap/control/command.hpp"

#include "subsystems/odometry/OdometrySubsystem.hpp"

#include "drivers.hpp"

namespace commands
{
using subsystems::OdometrySubsystem;
using tap::communication::serial::Remote;

class OdometryPointForwardsCommand : public tap::control::Command
{
public:
    OdometryPointForwardsCommand(src::Drivers* drivers, OdometrySubsystem* odometry)
        : drivers(drivers),
          odometry(odometry)
    {
        addSubsystemRequirement(odometry);
    }

    void initialize() override {
    };
    
    void execute() override {
        odometry->pointForwards();
    };

    void end(bool) override {};

    bool isFinished() const {return !drivers->remote.isConnected();};

    const char* getName() const override { return "point forwards odometry command"; }

private:
    src::Drivers* drivers;
    OdometrySubsystem* odometry;
};
}  // namespace commands
