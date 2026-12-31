#pragma once
#include "LauncherHeat.hpp"

#include "tap/communication/serial/ref_serial_data.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"

#include "drivers.hpp"

namespace subsystems{
    

using namespace tap::communication::serial;

class ShotCounter
{

public:
    enum BarrelType
    {
        TURRET_17MM_EITHER = 0,
        TURRET_17MM_1 = 1,
        TURRET_17MM_2 = 2,
        TURRET_42MM = 3,
    };


    ShotCounter(src::Drivers* drivers, BarrelType barrel, tap::motor::DjiMotor* index) : drivers(drivers), barrel(barrel), index(index)  {
        resetAll();
    }

    bool canShootAgain() {
        return heat.canCharge(drivers->refSerial.getRobotData().turret.heatLimit,
                              getHeatPerBall() * HEAT_PER_BALL_MULT);
    }

    uint32_t getTimesIncremented() {
        return timesIncremented;
    }

    void resetAll() {
        timesIncremented=0;

        heat.reset(tap::arch::clock::getTimeMilliseconds());
    }

    int32_t getEstHeat(){
        return heat.value();
    }
    
    float getEstHeatRatio() {
        const auto limit = drivers->refSerial.getRobotData().turret.heatLimit;
        if (limit && drivers->refSerial.getRefSerialReceivingData())
            return static_cast<float>(heat.value()) / limit;
        return 0;
    }
    
    
    void update() {
        heat.cool(tap::arch::clock::getTimeMilliseconds(),
                  drivers->refSerial.getRobotData().turret.coolingRate);
    }
    
    void incrementTargetNumBalls(){
        timesIncremented++;
        heat.charge(getHeatPerBall());
    }
    

private:
    src::Drivers* drivers;
    BarrelType barrel;
    tap::motor::DjiMotor* index;
    
    LauncherHeat heat;
    uint32_t timesIncremented = 0;

    uint32_t getHeatPerBall() const {
        return barrel == BarrelType::TURRET_42MM ? kHeatPer42mm : kHeatPer17mm;
    }
    
    // Rounds of heat room required before each shot.
#if defined(HERO)
    static constexpr uint32_t HEAT_PER_BALL_MULT = 1;
#else
    static constexpr uint32_t HEAT_PER_BALL_MULT = kSentryEstimatedRounds;
#endif
};

} // namespace subsystems
