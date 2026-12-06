#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"

#include "OdometrySubsystem.hpp"
#include "OdometrySubsystemConstants.hpp"
#include "OdometryUnit.hpp"

namespace subsystems {

class drivetrainOdometry : public OdometryUnit
{
    public:
        drivetrainOdometry(DrivetrainSubsystem* drivetrain):drivetrain(drivetrain)
        {

        }



    // https://control.ros.org/rolling/doc/ros2_controllers/doc/mobile_robot_kinematics.html
    void updateOdometry(){
        
        float wheelVel[4];
        
        float matrix[3][4];
        float matrixResult[3];


        // Matrix Components
        for (int motor = 0; motor < 4; motor++)
        {
            matrix[0][motor] = sin((motor-1)*angleBetweenWheels + angleOffset);
            matrix[1][motor] = -cos((motor-1)*angleBetweenWheels + angleOffset);
            matrix[2][motor] = -baseRadius;

            wheelVel[motor] = drivetrain->motorArray[motor]->getEncoder()->getVelocity(); // Radians Per Second
        }

        // Figure out how to solve for Vx Vy, and rotational velocity components of resultant matrix?
        
        
        
        
        // Update Postition
        uint32_t CurrentTime = tap::arch::clock::getTimeMilliseconds();
        int timeElapsed = (int)(timeLastMeasurement - CurrentTime) / 1000.0; // In milliseconds
        timeLastMeasurement = CurrentTime;

        rawX += velX*(timeElapsed);
        rawY += velY*(timeElapsed);
        angle += angularVel*(timeElapsed);

        angle = fmod(angle, 2*PI);
    }



    // gets the actual encoder value x. doesn't change after relocalize
    float getRawX(){
        return rawX;
    }

    // gets the actual encoder value y. doesn't change after relocalize
    float getRawY(){
        return rawY;
    }




    float getXVel(){
        return velX;
    }

    float getYVel(){
        return velY;
    }




    private:
        DrivetrainSubsystem* drivetrain;

        float baseRadius = 1;
        float wheelRadius = 1;
        float angleBetweenWheels = 2*PI/4;
        float angleOffset = 0; // angle offset of wheel from forward facing

        float velX; 
        float velY; 
        float angularVel;
        uint32_t timeLastMeasurement = 0;

        float rawX = 0;
        float rawY = 0;
        float angle = 0;
};

}