#pragma once
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/control/subsystem.hpp"

#include "ShotCounter.hpp"
#include "IndexerUnit.hpp"
#include "IndexerSubsystem.hpp"
#include "drivers.hpp"

namespace subsystems
{

class SingleIndexerSubsystem : public IndexerSubsystem
{



public:

    SingleIndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* index, bool enableHoming);

    ~SingleIndexerSubsystem() {}

    virtual void finishInitialize();

    virtual void finishRefresh();

    virtual void finishStopIndex();

    virtual bool tryShootOnce();
    virtual void forceShootOnce();

    virtual float getEstHeatRatio();
    virtual bool heatAllowsShooting();
    virtual float getTotalNumBallsShot();


    void indexNearest();

protected:

    virtual void doHomingTransitions();
    virtual void homeIndexer();



private:
    ShotCounter counter;

    IndexerUnit unit;

    tap::arch::MilliTimeout timeoutUnjam;
    bool isAutoUnjamming = false;
    bool shouldIndexNearest = false;

    tap::arch::MilliTimeout timeoutHome;
    enum class HomingState : uint8_t {
        NEED_TO_HOME = 1,
        HOMING = 2,
        HOMED = 3,
        GAVE_UP_HOMING = 4   // timed out: probably out of projectiles
    };

    int homingCounter = 0;

    bool doPositionControl;

    bool temporaryVelocityControl = false;

    HomingState homingState;
    bool enableHoming;

};
} //namespace subsystems