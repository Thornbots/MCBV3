#pragma once

#include "OdometrySubsystem.hpp"
#include "OdometryUnit.hpp"
#include "OdometrySubsystemConstants.hpp"
#include "controllers/OdoController.hpp"

#if defined(odo_sysid)
#include <random>

// Read these over SWD while the motor shakes. README.md#system-identification
inline int voltageOdo = 0;
inline float velocityOdo = 0;
#endif

namespace subsystems {
class I2cOdometry : public OdometryUnit
{
    public:
        src::Drivers* drivers;
        tap::motor::DjiMotor* odoMotor;
        subsystems::OdoController odoController;  // default constructor


        float odoMotorVoltage, driveTrainEncoder, odoEncoderCache, driveTrainAngularVelocity, odoAngleRelativeWorld, odoAngularVelocity;
        bool odoMotorEnabled = false;

        Vector2d odoOffset = Vector2d(0, 0);
        float encoderOffsetOdo = odo::ODO_OFFSET;
#if defined(odo_sysid)
        std::mt19937 gen{std::mt19937::default_seed};
        std::uniform_int_distribution<int> distOdo{-odo::ODO_DIST_RANGE, odo::ODO_DIST_RANGE};
#endif

    
    public:
    
        I2cOdometry(src::Drivers* drivers, tap::motor::DjiMotor* odoMotor): drivers(drivers), odoMotor(odoMotor){
            odoMotor->initialize();
        }


        void refresh(){
            if(!odoMotorEnabled){
                odoMotor->setDesiredOutput(odoMotorVoltage);
            }
        }




        // gets the actual encoder value x. doesn't change after relocalize
        float getRawX(){ return drivers->i2c.odom.getX(); }
        // gets the actual encoder value y. doesn't change after relocalize
        float getRawY(){ return drivers->i2c.odom.getY(); }


        float getXVel(){ return drivers->i2c.odom.getXVel(); }
        float getYVel(){ return drivers->i2c.odom.getYVel(); }





        float getOdoVel(){ return odoMotor->getEncoder()->getVelocity(); }
        float getOdoEncoderValue() { return std::fmod(odoMotor->getEncoder()->getPosition().getUnwrappedValue() + encoderOffsetOdo, 2 * PI); }

        int getOdoVoltage(
            [[maybe_unused]] float driveTrainAngularVelocity,
            [[maybe_unused]] float odoAngleRelativeWorld,
            [[maybe_unused]] float odoAngularVelocity,
            [[maybe_unused]] float desiredAngleWorld,
            [[maybe_unused]] float inputVel,
            [[maybe_unused]] float dt) {
        #if defined(odo_sysid)
            voltageOdo = distOdo(gen);
            velocityOdo = odoAngularVelocity;
            return voltageOdo;
        #elif defined(drivetrain_sysid)
            return 0;
        #else
            return 1000 * odoController.calculate(odoAngleRelativeWorld, odoAngularVelocity, driveTrainAngularVelocity, desiredAngleWorld, inputVel, dt);
        #endif
        }


        
        void updateMotor(float targetOdo, float odoAngleRelativeWorld, float odoVelRelativeWorld, float driveTrainAngularVelocity) {
            odoMotorEnabled = true;
            odoMotorVoltage = getOdoVoltage(driveTrainAngularVelocity, std::fmod(odoAngleRelativeWorld, 2 * PI), odoVelRelativeWorld, targetOdo, 0, odo::dt);
            odoMotor->setDesiredOutput(odoMotorVoltage);

        }

        void stopMotors() {
            odoMotorEnabled = false;
            odoMotorVoltage = 0;

            odoController.clearBuildup();
        }









};
}