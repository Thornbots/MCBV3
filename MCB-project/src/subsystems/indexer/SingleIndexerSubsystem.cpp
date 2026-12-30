#include "SingleIndexerSubsystem.hpp"
#include <cmath>

namespace subsystems {
using namespace tap::communication::serial;
using namespace subsystems::indexer;

SingleIndexerSubsystem::SingleIndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* index, bool enableHoming)
    : IndexerSubsystem(drivers, index),
    counter(drivers, ShotCounter::BarrelType::TURRET_17MM_EITHER, index),
    unit(drivers, index, REV_PER_BALL/GEAR_RATIO, REV_PER_BALL),
    homingState(HomingState::NEED_TO_HOME),
    enableHoming(enableHoming)
    {}

void SingleIndexerSubsystem::finishInitialize() {
    unit.initialize();
}

void SingleIndexerSubsystem::finishRefresh() {
#ifdef SENTRY
    if (drivers->mapping.isActive()) {
        motorIndexer->setDesiredOutput(0);
        return;
    }
#endif
    if(enableHoming){
        doHomingTransitions();
        if (homingState==HomingState::HOMING) {
            homeIndexer();
        }
    }
    
    if(drivers->remote.isConnected()) {
        if(homingState>=HomingState::HOMED || !enableHoming) {
            if(isManualUnjamming){
                shouldIndexNearest = true;
                unit.velocityControl(UNJAM_BALL_PER_SECOND);
            } else if (isStopped || !refPoweringIndex()){
                shouldIndexNearest = false;
                unit.oldVelocityControl(0);
            } else {
                if(!isStopped&&shouldIndexNearest){
                    unit.indexNearest();
                    shouldIndexNearest = false;
                }
                unit.positionControl();
            }
        }
    } else {
        motorIndexer->setDesiredOutput(0);
    }
    
    counter.update();
}

void SingleIndexerSubsystem::finishStopIndex() {
    temporaryVelocityControl = false;
    shouldIndexNearest = true;
}

void SingleIndexerSubsystem::forceShootOnce() {
    unit.shootOnce();
    counter.incrementTargetNumBalls();
    justShot();
}

bool SingleIndexerSubsystem::tryShootOnce() {
    bool r = canShoot();
    if(r) forceShootOnce();
    return r;
}

float SingleIndexerSubsystem::getEstHeatRatio(){
    return counter.getEstHeatRatio();
}
bool SingleIndexerSubsystem::heatAllowsShooting(){
    return counter.canShootAgain();
}

float SingleIndexerSubsystem::getTotalNumBallsShot(){
    return counter.getTimesIncremented();
}

void SingleIndexerSubsystem::doHomingTransitions(){
    if(!(isIndexOnline() && refPoweringIndex()) && homingState>=HomingState::HOMED){
        homingState = HomingState::NEED_TO_HOME;
    }
    if(isIndexOnline() && refPoweringIndex() && homingState==HomingState::NEED_TO_HOME && drivers->recal.getIsImuReady() && drivers->remote.isConnected()){
        homingState=HomingState::HOMING;
        timeoutHome.restart(1000*HOMING_TIMEOUT);
        unit.clearBuildup();
    }
}

void SingleIndexerSubsystem::homeIndexer() {
    temporaryVelocityControl = true;
    unit.velocityControl(HOMING_BALLS_PER_SECOND);
    if (abs(motorIndexer->getTorque()) > 2000) {
        homingCounter++;
    } else {
        homingCounter = 0;
    }
    bool done = false;
    if (homingCounter >= 100) {
        done = true;
        homingState = HomingState::HOMED;
        unit.doAfterHomingOffset();
    }
    if(timeoutHome.isExpired()){
        done = true;
        homingState = HomingState::GAVE_UP_HOMING;
        unit.doGiveUpHomingOffset();
    }
    if(done){
        homingCounter = 0;
        temporaryVelocityControl = false;
        unit.velocityControl(0);
    }
}

void SingleIndexerSubsystem::indexNearest() {
    unit.indexNearest();
}


}  // namespace subsystems
