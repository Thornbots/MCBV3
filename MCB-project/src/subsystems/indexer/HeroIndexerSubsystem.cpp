#include "HeroIndexerSubsystem.hpp"

namespace subsystems
{

HeroIndexerSubsystem::HeroIndexerSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* indexTop, tap::motor::DjiMotor* indexBottom)
    : IndexerSubsystem(drivers, indexBottom),
    counter(drivers, ShotCounter::BarrelType::TURRET_42MM, indexTop),
    unitTop(   drivers, indexTop,    REV_PER_BALL,        REV_PER_BALL*GEAR_RATIO),
    unitBottom(drivers, indexBottom, REV_PER_BALL_BOTTOM, REV_PER_BALL_BOTTOM*GEAR_RATIO)
{}

void HeroIndexerSubsystem::finishInitialize() {
    unitTop.initialize();
    unitBottom.initialize();
    Board::DigitalInPinB12::configure(modm::platform::Gpio::InputType::Floating);
    
    state = HeroIndexerState::LOADING_THEN_DONE;
    timeoutExtra.stop();
}

void HeroIndexerSubsystem::finishRefresh() {
    if(state==HeroIndexerState::DONE && !isProjectileAtBeam()){
        state = HeroIndexerState::LOADING_THEN_DONE;
    }
    if(state == HeroIndexerState::INDEXING && !isProjectileAtBeam()){
        state = HeroIndexerState::INDEXING_EXTRA;
        timeoutExtra.restart(1000*INDEXING_EXTRA_TIME);
    }
    if(state == HeroIndexerState::INDEXING_EXTRA && timeoutExtra.isExpired()){
        state = HeroIndexerState::LOADING_THEN_DONE;
        timeoutExtra.stop();
    }
    if(state == HeroIndexerState::LOADING_THEN_DONE && isProjectileAtBeam()){
        state = HeroIndexerState::DONE;
    }
    
    doAutoUnjam(unitBottom.index, timeoutUnjam, isAutoUnjamming);
    bool unjam = isManualUnjamming||isAutoUnjamming;
    if(unjam) state = HeroIndexerState::LOADING_THEN_DONE; // otherwise DONE would stop the motors first
    
    
    if(!drivers->remote.isConnected() || state==HeroIndexerState::DONE || isStopped){
        unitTop.oldVelocityControl(0);
        unitBottom.oldVelocityControl(0);
    } else if(unjam) {
        state = HeroIndexerState::LOADING_THEN_DONE;
        unitTop.oldVelocityControl(UNJAM_BALL_PER_SECOND); 
        unitBottom.oldVelocityControl(UNJAM_BALL_PER_SECOND);
    } else if(state==HeroIndexerState::INDEXING || state==HeroIndexerState::INDEXING_EXTRA) {
        unitTop.oldVelocityControl(20); // balls/s
        unitBottom.oldVelocityControl(0);
    } else if(state==HeroIndexerState::LOADING_THEN_DONE){
        unitTop.oldVelocityControl(10); // the top must also turn while loading
        unitBottom.oldVelocityControl(LOAD_BALL_PER_SECOND);
    }

    counter.update();
}

void HeroIndexerSubsystem::finishStopIndex() {
}


bool HeroIndexerSubsystem::isProjectileAtBeam(){
    return !Board::DigitalInPinB12::read();
}

bool HeroIndexerSubsystem::tryShootOnce() { 
    bool r = canShoot();
    if(r) forceShootOnce();
    return r;
}

void HeroIndexerSubsystem::forceShootOnce() {
    if(state==HeroIndexerState::DONE) {
        state = HeroIndexerState::INDEXING_EXTRA;
        timeoutExtra.restart(1000*INDEXING_EXTRA_TIME);
        counter.incrementTargetNumBalls();
        justShot();
    }
}




float HeroIndexerSubsystem::getEstHeatRatio(){
    return counter.getEstHeatRatio();
}
bool HeroIndexerSubsystem::heatAllowsShooting(){
    return counter.canShootAgain();
}

float HeroIndexerSubsystem::getTotalNumBallsShot(){
    return counter.getTimesIncremented();
}

} // namespace subsystems