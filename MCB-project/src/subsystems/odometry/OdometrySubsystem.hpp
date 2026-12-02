#pragma once
#include <random>

#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/communication/sensors/buzzer/buzzer.hpp"
#include "tap/communication/serial/remote.hpp"

#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"

#include "controllers/OdoController.hpp"
#include "DrivetrainOdometry.hpp"
#include "OdometrySubsystemConstants.hpp"

#include "drivers.hpp"
#include "util/Vector2d.hpp"

#include "OdometrySubsystem.hpp"


namespace subsystems
{

class OdometrySubsystem : public tap::control::Subsystem
{

private:  // Private Variables
    src::Drivers* drivers;
    OdoController odoController;  // default constructor


    static constexpr float targetOdoAngleWorld = 0;
    
    // changes as a result of relocalizeTo, used in getX and getY. Field frame
    float offsetX = 0.0f;
    float offsetY = 0.0f;


    // team from the referee, which picks the start; red until it says blue
    bool isBlue = false;

    
    bool navigationLocalized = false;
    Vector2d aimPosition{0.0f, 0.0f};
    Vector2d lastPodPosition{0.0f, 0.0f};

    // for sysid
    std::mt19937 gen{std::mt19937::default_seed};
    std::uniform_int_distribution<int> distOdo;
    Vector2d odoOffset = Vector2d(0, 0);




    void updateAimPosition();

    // gets the actual encoder value x. doesn't change after relocalize
    float getRawX();
    // gets the actual encoder value y. doesn't change after relocalize
    float getRawY();
   


    

public:  // Public Methods
    OdometryUnit* odoUnit;


    OdometrySubsystem(src::Drivers* drivers, OdometryUnit* odoUnit);


    void initialize();

    // getX/getY include the navigation offset replaced by relocalizeTo. Raw
    // getAimX/getAimY are the field-aligned pod coordinates sent in POSE.
    // Team selection initializes the raw field origin and startup heading.


    void refresh() override;

    /*
    * tells the motor to move the odometry to its specified angle calculated in update();
    */




    // getX/getY include the navigation offset replaced by relocalizeTo. Raw
    // getAimX/getAimY are the field-aligned pod coordinates sent in POSE.
    // Raw aim starts at zero; team selection never reanchors accumulated position.

    // gives x accounting for relocalize offset
    float getX();
    
    // gives y accounting for relocalize offset
    float getY();

    // Continuous field-aligned pod odometry for POSE and aim; never relocalized.
    float getAimX();
    float getAimY();
    
    float getXVel();
    float getYVel();

    // sets the offsets so that if the odo pods don't move after you call this, getX and getY return newX and newY
    void relocalizeTo(float newX, float newY);
    bool isNavigationLocalized() const { return navigationLocalized; }

    // Navigation position of the power-on point (aim is zero there): the team start the
    // Jetson sent, refined by later RELOCALIZEs. Valid once isNavigationLocalized().
    float getBootX() const { return offsetX; }
    float getBootY() const { return offsetY; }

    // Field yaw of the heading at power-on (the pods' and IMU's zero): PI/2 both teams.
    float getStartYaw();
};



}  // namespace subsystems
