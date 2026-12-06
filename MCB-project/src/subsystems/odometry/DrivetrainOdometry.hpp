#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"

#include "OdometrySubsystem.hpp"
#include "OdometrySubsystemConstants.hpp"
#include "OdometryUnit.hpp"

namespace subsystems {

class drivetrainOdometry : public OdometryUnit
{
    public:
        drivetrainOdometry(DrivetrainSubsystem* drivetrain , GimbalSubsystem* gimbal):drivetrain(drivetrain), gimbal(gimbal)
        {

        }



    // https://control.ros.org/rolling/doc/ros2_controllers/doc/mobile_robot_kinematics.html
    void updateOdometry(){
        
        float wheelVel[4];

        for (int motor = 0; motor < 4; motor++)
        {
            wheelVel[motor] = drivetrain->motorArray[motor]->getEncoder()->getVelocity(); // Radians Per Second
        }



    
        /*  
        // Original encoder position

        ↙      -     ↖

                ->  (Encoder)
            
        ↘      -     ↗

                         ↘  World origin, or wherever it is

        -------------------------

        // Adjusted Coordinate frame 
                
                <-      
                        
        |        ->      ^
        v     Adjusted   |    
              Encoder   

                ->

                |    World origin, or wherever it is   
                V   

        */


        // X&Y velocities relative to the adjusted encoder (45 degree offset)
        float relativeXvel = wheelVel[0] + wheelVel[2];
        float relativeYvel = wheelVel[1] + wheelVel[3];


                                // World origin      -    // Adjusted Robot Base Direction
        float angleAdjustment = drivetrain->imuAngle -  (gimbal->getYawEncoderValue() - (PI/4)); 


        // Adjust X and Y components to world coordinates                        // Convert to meters per second
        velX = (relativeXvel*sin(angleAdjustment) + relativeYvel*sin(angleAdjustment)) * wheelRadius;
        velY = (relativeXvel*cos(angleAdjustment) + relativeYvel*cos(angleAdjustment)) * wheelRadius;
        // Meters per Second

        
        
        // Update Postition
                        // Update happens once every millisecond
        rawX += velX*(0.001);
        rawY += velY*(0.001);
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
        GimbalSubsystem* gimbal;

        float wheelRadius = 1;

        float velX; 
        float velY; 

        float rawX = 0;
        float rawY = 0;
};
}