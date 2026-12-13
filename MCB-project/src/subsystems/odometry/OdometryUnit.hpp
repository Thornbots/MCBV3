#pragma once

class OdometryUnit
{
    public:
        // DEBUGGING REMOVE FROM HERE 
        float wheelVel[4];

        virtual void refresh() = 0;

        
        // Both Odometry Type Methods
        // gets the actual encoder value x. doesn't change after relocalize
        virtual float getRawX() = 0;

        // gets the actual encoder value y. doesn't change after relocalize
        virtual float getRawY() = 0;


        virtual float getXVel() = 0;
        virtual float getYVel() = 0; 



        // I2C Odometry Methods
        virtual void stopMotors() = 0; 
        virtual void updateMotor(float targetOdo, float odoAngleRelativeWorld, float odoVelRelativeWorld, float driveTrainAngularVelocity) = 0;
        
        virtual float getOdoEncoderValue() = 0;
        virtual float getOdoVel() = 0;


        
        // Drivetrain Odometry Methods




    private:


};