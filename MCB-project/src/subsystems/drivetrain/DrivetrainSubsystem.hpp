#pragma once
#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"
#include "ChassisController.hpp"

#include "drivers.hpp"

namespace subsystems
{

class DrivetrainSubsystem : public tap::control::Subsystem
{
 
private:
    src::Drivers* drivers;

    Pose2d lastDrive;

    float motorCurrent[4] = {0.0f,0.0f,0.0f,0.0f};

    float motorVel[4] = {0.0f,0.0f,0.0f,0.0f};

    ChassisController controller;

    tap::algorithms::SmoothPid rotationPIDController;
    float boost;
    float throttle;

public:
#ifdef MCB_HOSTED
    Pose2d getHostedTargetVelocity() const { return controller.hostedTargetVelocity; }
#endif
    float powerLimit;
    float angularVel;
    DrivetrainSubsystem(src::Drivers* driver, tap::motor::DjiMotor* motorOne, tap::motor::DjiMotor* motorTwo, tap::motor::DjiMotor* motorThree, tap::motor::DjiMotor* motorFour);
    tap::motor::DjiMotor* motorArray[4];


    float imuAngle;

    int linearVelocityMultiplierTimes100;
    bool isInControllerMode;
    bool isInKeyboardMode;
    bool isBeyblading;
    bool isPeeking;
    bool isPeekingLeft;

    void initialize();

    void refresh() override;
    void setTargetTranslation(Pose2d drive, bool boost);

    void setTargetPosition(Vector2d targetPosition, Pose2d currentPosition, Pose2d inputVelocity);
    void resetPositionIntegral() { controller.resetPositionIntegral(); }
    void stopMotors();

    float calculateRotationPID(float error);

private:
    void updatePowerLimit();

};
}  // namespace subsystems
