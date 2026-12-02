#pragma once

#include "tap/communication/serial/remote.hpp"
#include "tap/control/command.hpp"

#include "subsystems/odometry/OdometrySubsystem.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"

#include "drivers.hpp"

namespace commands
{
using subsystems::OdometrySubsystem;
using subsystems::GimbalSubsystem;
using tap::communication::serial::Remote;

class OdometryPointForwardsCommand : public tap::control::Command
{
public:
    OdometryPointForwardsCommand(src::Drivers* drivers, OdometrySubsystem* odometry, GimbalSubsystem* gimbal)
        : drivers(drivers),
          odometry(odometry), 
          gimbal(gimbal)
    {
        addSubsystemRequirement(odometry);
    }

    void initialize() override {
    };
    
    void execute() override {
        odoAngleRelativeWorld = gimbal->getYawAngleRelativeWorld() - gimbal->getYawEncoderValue() + odometry->odoUnit->getOdoEncoderValue();
        odoVelRelativeWorld = drivers->bmi088.getGz() - gimbal->getYawVel() + odometry->odoUnit->getOdoVel();
        float dtAngularVelo = drivers->bmi088.getGz() - gimbal->getYawVel();
        odometry->odoUnit->updateMotor(-dtAngularVelo/200, odoAngleRelativeWorld, odoVelRelativeWorld, dtAngularVelo);
    };

    void end(bool) override {};

    bool isFinished() const {return !drivers->remote.isConnected();};

    const char* getName() const override { return "point forwards odometry command"; }

private:
    src::Drivers* drivers;
    OdometrySubsystem* odometry;
    GimbalSubsystem* gimbal;

    float odoAngleRelativeWorld, odoVelRelativeWorld;
};
}  // namespace commands
