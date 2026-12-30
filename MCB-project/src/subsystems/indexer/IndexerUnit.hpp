#pragma once
#include "IndexerSubsystemConstants.hpp"

#include "tap/communication/serial/ref_serial_data.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"

#include "drivers.hpp"
#include "IndexerController.hpp"


namespace subsystems{

class IndexerUnit
{

public:

    IndexerUnit(src::Drivers* drivers, tap::motor::DjiMotor* index, float shaftRevPerBall, float motorRevPerBall) : index(index), drivers(drivers), shaftRevPerBall(shaftRevPerBall), motorRevPerBall(motorRevPerBall)  {
        
    }

    void initialize() {
        index->initialize();
    }

    void positionControl(){
        index->setDesiredOutput(getIndexerVoltage(index->getEncoder()->getPosition().getUnwrappedValue()/GEAR_RATIO, getCurrentOutputVelo(), targetIndexerPosition, 0, DT));
    }

    void velocityControl(float ballsPerSecond){
        index->setDesiredOutput(getIndexerVoltage(0, getCurrentOutputVelo(), 0, ballsPerSecond/shaftRevPerBall, DT));
    }
    
    void oldVelocityControl(float ballsPerSecond) {
        indexPIDController.runControllerDerivateError(ballsPerSecond * 60.0f * motorRevPerBall - (index->getEncoder()->getVelocity() * 30.0f / PI), 1);

        index->setDesiredOutput(static_cast<int32_t>(indexPIDController.getOutput()));
    }
    
    void shootOnce() {
        targetIndexerPosition+=getPositionIncrement(); 
    }
    
    
    void clearBuildup() {
        indexerController.clearBuildup();
    }
    
    void doAfterHomingOffset() {
        index->getEncoder()->resetEncoderValue();
        targetIndexerPosition = getPositionIncrement()*INITIAL_INDEX_OFFSET;
    }
    
    void doGiveUpHomingOffset() {
        targetIndexerPosition = index->getEncoder()->getPosition().getUnwrappedValue()/GEAR_RATIO;
    }
    
    // Only moves forward: calling it every tick would keep indexing.
    void indexNearest() {        
        float currentPos = index->getEncoder()->getPosition().getUnwrappedValue()/GEAR_RATIO;
        targetIndexerPosition = (std::ceil((currentPos - getPositionIncrement()*INITIAL_INDEX_OFFSET)
        /getPositionIncrement())
        + INITIAL_INDEX_OFFSET)
        * getPositionIncrement();
    }

    tap::motor::DjiMotor* index;
    
private:
    src::Drivers* drivers;
    
    // of the output shaft
    float shaftRevPerBall;

    float motorRevPerBall;
    
    tap::algorithms::SmoothPid indexPIDController{PID_CONF_INDEX};

    
    float targetIndexerPosition = 0;
        
    IndexerController indexerController;
    
    
    tap::arch::MilliTimeout timeoutUnjam;
    bool isAutoUnjamming = false;
    
    
    
    float getCurrentOutputVelo() {
        return index->getEncoder()->getVelocity()/GEAR_RATIO;
    }

    float getPositionIncrement(){
        return 2*PI*shaftRevPerBall;
    }
    
    
    // rad and rad/s at the output shaft
    int getIndexerVoltage(float currentPosition, float currentVelocity, float targetPosition, float inputVelocity, float deltaT) {
        return 1000 * indexerController.calculate(currentPosition, currentVelocity, targetPosition, inputVelocity, deltaT); 
    }
};

} // namespace subsystems
