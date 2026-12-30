#pragma once

class OdometryUnit
{
    public:
        virtual void refresh() = 0;

        
        virtual float getRawX() = 0;

        virtual float getRawY() = 0;


        virtual float getXVel() = 0;
        virtual float getYVel() = 0; 



        virtual void stopMotors() = 0; 
        virtual void updateMotor(float targetOdo, float odoAngleRelativeWorld, float odoVelRelativeWorld, float driveTrainAngularVelocity) = 0;
        
        virtual float getOdoEncoderValue() = 0;
        virtual float getOdoVel() = 0;


        




    private:


};