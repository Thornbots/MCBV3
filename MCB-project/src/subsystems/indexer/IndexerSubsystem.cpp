#include "IndexerSubsystem.hpp"
#include <cmath>
#include "IndexerSubsystemConstants.hpp"

namespace subsystems {
using namespace tap::communication::serial;

IndexerSubsystem::IndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* index)
    : tap::control::Subsystem(drivers),
    drivers(drivers),
    motorIndexer(index)
    {}

void IndexerSubsystem::initialize() {
    drivers->commandScheduler.registerSubsystem(this);
    timer.stop();
    
    finishInitialize();
}

void IndexerSubsystem::refresh() {
    
    if(timer.execute()) {
        tryShootOnce();
        if(numShotsRemaining>0) numShotsRemaining--;
        if(numShotsRemaining==0) stopIndexingAtRate();
    }
    
    finishRefresh();
}


bool IndexerSubsystem::indexAtRate(float inputShotsPerSecond) {
    if(inputShotsPerSecond<=0){
        stopIndexingAtRate();
        return false;
    }
    
    isManualUnjamming = false;
    isStopped = false;
    bool shootImmediately = isDoneIndexingAtRate();
    
    if(shootImmediately){
        tryShootOnce();
    }
    
    if(shotsPerSecond!=inputShotsPerSecond) {
        timer.restart(1000/inputShotsPerSecond);
    }
    shotsPerSecond=inputShotsPerSecond;
    numShotsRemaining = -1;
    return shootImmediately;
}

bool IndexerSubsystem::indexNShotsAtRate(float inputShotsPerSecond, int numShots) {
    if(numShots<=0){
        stopIndexingAtRate();
        return false;
    } 
    bool shotImmediately = indexAtRate(inputShotsPerSecond);
    numShotsRemaining = numShots;
    if(shotImmediately) 
        numShotsRemaining--;
        
    if(numShotsRemaining==0) stopIndexingAtRate();
            
    return shotImmediately;
}


void IndexerSubsystem::stopIndexingAtRate() {
    shotsPerSecond = 0;
    numShotsRemaining = 0;
    timer.stop();
    isManualUnjamming = false;
}

bool IndexerSubsystem::isDoneIndexingAtRate() {
    return timer.isStopped();
}

void IndexerSubsystem::stopIndex() {
    stopIndexingAtRate();
    isStopped = true;
    finishStopIndex();
}

void IndexerSubsystem::idle() {
    stopIndexingAtRate();
    isStopped = false;
}


void IndexerSubsystem::manualUnjam() {
    stopIndexingAtRate();
    isStopped = false;
    isManualUnjamming = true;
}



bool IndexerSubsystem::isProjectileAtBeam() {
    return true;
}

bool IndexerSubsystem::isIndexOnline() {
    return motorIndexer->isMotorOnline();
}

bool IndexerSubsystem::refPoweringIndex() {
    return drivers->refWrapper.refPoweringIndex();
}


bool IndexerSubsystem::canShoot() {
    return isIndexOnline() && heatAllowsShooting() && refPoweringIndex() && isProjectileAtBeam() &&
        tap::arch::clock::getTimeMilliseconds() - lastShotTime >= MIN_SHOT_INTERVAL_MS;
}

void IndexerSubsystem::justShot() {
    lastShotTime = tap::arch::clock::getTimeMilliseconds();
}
     
int IndexerSubsystem::getMeasurement() {
    return motorIndexer->getTorque();
}

bool IndexerSubsystem::autoUnjamTrigger(tap::motor::DjiMotor* unjamMotor) {
    return unjamMotor->getTorque()>AUTO_UNJAM_TORQUE_THRES;
}

void IndexerSubsystem::doAutoUnjam(tap::motor::DjiMotor* unjamMotor, tap::arch::MilliTimeout& timeoutUnjam, bool& isAutoUnjamming) {
    if(isAutoUnjamming){
        if(timeoutUnjam.isExpired()){
            timeoutUnjam.stop();
            isAutoUnjamming = false;
        }
    }

    if(autoUnjamTrigger(unjamMotor)){
        if(timeoutUnjam.isStopped()){
            timeoutUnjam.restart(AUTO_UNJAM_TIME_UNDER_THRESH*1000);
        }

        if(timeoutUnjam.isExpired()){
            isAutoUnjamming = true;
            timeoutUnjam.restart(AUTO_UNJAM_TIME_UNJAMMING*1000);
            IndexerSubsystem::indexAtRate(UNJAM_BALL_PER_SECOND);
        }
    }
}

} //namespace subsystems
