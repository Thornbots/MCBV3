#pragma once

#include "IndexerSubsystem.hpp"
#include "ShotCounter.hpp"
#include "IndexerUnit.hpp"

namespace subsystems
{

class HeroIndexerSubsystem : public IndexerSubsystem
{

public:
    HeroIndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* indexTop, tap::motor::DjiMotor* indexBottom);

    ~HeroIndexerSubsystem() {}

    
    virtual void finishInitialize();

    virtual void finishRefresh();

    virtual void finishStopIndex();
    
    
    virtual bool tryShootOnce();
    
    virtual void forceShootOnce();

    virtual float getEstHeatRatio();
    virtual bool heatAllowsShooting();
    virtual float getTotalNumBallsShot();


    virtual bool isProjectileAtBeam();

private: 
    ShotCounter counter;
    
    IndexerUnit unitTop;
    IndexerUnit unitBottom;
    
    bool isAutoUnjamming;
    tap::arch::MilliTimeout timeoutUnjam;
    
    tap::arch::MilliTimeout timeoutExtra;
    

    enum class HeroIndexerState : uint8_t {
        INDEXING = 1,
        LOADING_THEN_DONE = 2,
        INDEXING_EXTRA = 4, // turns for INDEXING_EXTRA_TIME after the ball clears the beam
        DONE = 5,
    };

    HeroIndexerState state = HeroIndexerState::DONE;

    float startingBalls = 0;
    float extraBallsPerSecond = 0;
    };

} // namespace subsystems