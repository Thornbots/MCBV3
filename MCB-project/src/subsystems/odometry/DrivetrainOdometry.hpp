#pragma once

#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"

#include "OdometrySubsystem.hpp"
#include "OdometrySubsystemConstants.hpp"
#include "OdometryUnit.hpp"

namespace subsystems {
// Known wrong: not for navigation or aim (README.md#infantry-drivetrain-odometry-experimental).
class drivetrainOdometry : public OdometryUnit
{
public:


drivetrainOdometry(DrivetrainSubsystem* drivetrain , GimbalSubsystem* gimbal): drivetrain(drivetrain), gimbal(gimbal){
}


void refresh(){
    updateOdometry();
}




void updateOdometry(){

    float wheelVel[4];

    for (int motor = 0; motor < 4; motor++)
    {
        wheelVel[motor] = drivetrain->motorArray[motor]->getEncoder()->getVelocity(); // rad/s
    }





    // Axes rotated 45 degrees from the chassis.
    float relativeXvel = wheelVel[0] + wheelVel[2];
    float relativeYvel = wheelVel[1] + wheelVel[3];


    float angleAdjustment = drivetrain->imuAngle -  (gimbal->getYawEncoderValue() - (PI/4)); 


    velX = (relativeXvel*sin(angleAdjustment) + relativeYvel*sin(angleAdjustment)) * wheelRadius;
    velY = (relativeXvel*cos(angleAdjustment) + relativeYvel*cos(angleAdjustment)) * wheelRadius;



    rawX += velX*(0.001);
    rawY += velY*(0.001);
}



float getRawX(){
    return rawX;    
}

float getRawY(){
    return rawY;
}




float getXVel(){
    return velX;    
}

float getYVel(){
    return velY;    
}



virtual void stopMotors(){}; 
virtual void updateMotor(float, float, float, float){};

virtual float getOdoEncoderValue(){return 0;}
virtual float getOdoVel(){return 0;}





private:

DrivetrainSubsystem* drivetrain;
GimbalSubsystem* gimbal;

float wheelRadius = 1;

float velX; 
float velY; 

float rawX = 0;
float rawY = 0;

};
}