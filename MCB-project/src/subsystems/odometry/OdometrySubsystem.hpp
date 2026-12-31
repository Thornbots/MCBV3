#pragma once
#include <random>

#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/communication/sensors/buzzer/buzzer.hpp"
#include "tap/communication/serial/remote.hpp"

#include "tap/control/subsystem.hpp"

#include "DrivetrainOdometry.hpp"

#include "drivers.hpp"
#include "util/Vector2d.hpp"

#include "OdometrySubsystem.hpp"


namespace subsystems
{
using subsystems::GimbalSubsystem;

class OdometrySubsystem : public tap::control::Subsystem
{

private:
    src::Drivers* drivers;


    static constexpr float targetOdoAngleWorld = 0;
    
    // Field frame, set by relocalizeTo().
    float offsetX = 0.0f;
    float offsetY = 0.0f;


    
    bool navigationLocalized = false;
    Vector2d aimPosition{0.0f, 0.0f};
    Vector2d lastPodPosition{0.0f, 0.0f};

    std::mt19937 gen{std::mt19937::default_seed};
    std::uniform_int_distribution<int> distOdo;
    Vector2d odoOffset = Vector2d(0, 0);

    float odoAngleRelativeWorld, odoVelRelativeWorld;


    bool updateAimPosition();



    

public:
    OdometryUnit* odoUnit;
    GimbalSubsystem* gimbal;

    OdometrySubsystem(src::Drivers* drivers, OdometryUnit* odoUnit, GimbalSubsystem* gimbal);


    void initialize();


    void refresh() override;




    // Field frame: raw pods plus the navigation offset.

    float getX();
    
    float getY();

    // Continuous field-aligned pod odometry for POSE and aim; never relocalized.
    float getAimX();
    float getAimY();
    

    bool relocalizeTo(float newX, float newY);
    bool isNavigationLocalized() const { return navigationLocalized; }

    // Field position of the power-on point; valid once isNavigationLocalized().
    float getBootX() const { return offsetX; }
    float getBootY() const { return offsetY; }

    // Field yaw of the power-on heading, rad: PI/2 for both teams.
    float getStartYaw();


    void pointForwards();


    float getXVel();
    float getYVel();
   
};



}  // namespace subsystems
