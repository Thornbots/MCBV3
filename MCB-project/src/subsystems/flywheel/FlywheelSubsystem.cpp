#include "FlywheelSubsystem.hpp"
#include <cmath>

namespace subsystems {
    FlywheelSubsystem::FlywheelSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* flywheel1, tap::motor::DjiMotor* flywheel2) 
      : tap::control::Subsystem(drivers),
        drivers(drivers),
        motorFlywheel1(flywheel1),
        motorFlywheel2(flywheel2) {}

        /**
         * initializes the 2 flywheels
         */
    void FlywheelSubsystem::initialize() {
        drivers->commandScheduler.registerSubsystem(this);

        motorFlywheel1->initialize();
        motorFlywheel2->initialize();
    }
    
    /**
     * sets the target motor RPM of the flywheels
     */
    void FlywheelSubsystem::setTargetVelocity(int targetMotorRPM){
        if (startupCounter < 80 && drivers->remote.isConnected()) {
            startupCounter++;
            stopMotors();
        } else {
        this->targetMotorRPM = targetMotorRPM;
        flywheelPIDController1.runControllerDerivateError(targetMotorRPM - (motorFlywheel1->getEncoder()->getVelocity() * 30.0f / PI), 1);
        flywheelPIDController2.runControllerDerivateError(targetMotorRPM - (motorFlywheel2->getEncoder()->getVelocity() * 30.0f / PI), 1);

        flyWheel1Voltage = static_cast<int32_t>(flywheelPIDController1.getOutput());
        flyWheel2Voltage = static_cast<int32_t>(flywheelPIDController2.getOutput());
        }

        if (!drivers->remote.isConnected()) startupCounter = 0;
    }

    /**
     * refreshes flywheel output
     */
    void FlywheelSubsystem::refresh() {
        if (drivers->refSerial.getRefSerialReceivingData()) {
            const auto& turret = drivers->refSerial.getRobotData().turret;
            muzzleTrim.observe(turret.lastReceivedLaunchingInfoTimestamp, turret.bulletSpeed);
        }
        motorFlywheel1->setDesiredOutput(flyWheel1Voltage);
        motorFlywheel2->setDesiredOutput(flyWheel2Voltage);
    }

    /**
     * turn off
     */
    void FlywheelSubsystem::stopMotors() {
        flyWheel1Voltage = 0;
        flyWheel2Voltage = 0;
    }

    int FlywheelSubsystem::getShotRpm() const {
        return static_cast<int>(std::lround(FLYWHEEL_MOTOR_MAX_RPM * muzzleTrim.scale()));
    }

    void FlywheelSubsystem::setShotVelocity() { setTargetVelocity(getShotRpm()); }

    float FlywheelSubsystem::getShootingVelocity() {
        return targetMotorRPM * 2 * (FLYWHEEL_RADIUS_MM / 1000.0f) * PI / 60.0f;
    }

}  // namespace subsystems