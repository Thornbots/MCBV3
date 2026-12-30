#include "tap/architecture/clock.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/architecture/profiler.hpp"
#include "tap/communication/sensors/buzzer/buzzer.hpp"

#include "robots/RobotControl.hpp"

#include "drivers.hpp"
#include "util/CanBusHealthTelemetry.hpp"

static constexpr int RECALIBRATION_THRESHOLD_TIME = 15; // s
static constexpr int AUTORECALIBRATION_THRESHOLD_TIME = 60*3000; // ms

src::Drivers drivers;
RobotControl control{&drivers};
tap::arch::MilliTimeout autoRecalibrateTimeout;



void checkAutoRecalibrate() {
    if(drivers.remote.isConnected()){
        autoRecalibrateTimeout.stop(); 
    } else {
        if(autoRecalibrateTimeout.isStopped()){
            autoRecalibrateTimeout.restart(AUTORECALIBRATION_THRESHOLD_TIME);
        } 
        if(autoRecalibrateTimeout.execute()){
            autoRecalibrateTimeout.restart(AUTORECALIBRATION_THRESHOLD_TIME);
            drivers.recal.forceCalibration();
        }
    }
}


bool shouldExecuteScheduledRecalibration() {
    RefSerialData::Rx::GameStage currentGameStage = drivers.refSerial.getGameData().gameStage;
    return drivers.recal.isRequestingRecalibration() &&
           drivers.refSerial.getRefSerialReceivingData() &&
           (currentGameStage == RefSerial::Rx::GameStage::SETUP || currentGameStage == RefSerial::Rx::GameStage::INITIALIZATION) &&
           drivers.refSerial.getGameData().stageTimeRemaining < RECALIBRATION_THRESHOLD_TIME;
}




static void initializeIo(src::Drivers *drivers) {

    drivers->remote.initialize();
    drivers->digital.init();
    drivers->leds.init();

    // Safety: wait until the remote is off, so a live controller cannot move the robot at power-on
    // and shred its wires.
    const uint32_t powerOnStartUs = tap::arch::clock::getTimeMicroseconds();
    while (static_cast<uint32_t>(tap::arch::clock::getTimeMicroseconds() - powerOnStartUs) < 3000000U) {
        __WFI();
    }
    drivers->leds.set(tap::gpio::Leds::Red, true);
    int i = 0;
    while(i < 5000){
        drivers->remote.read();
        if(drivers->remote.isConnected())
            i = 0;
        else
            i++;
        modm::delay_us(10);
    }

    drivers->leds.set(tap::gpio::Leds::Blue, true);

    drivers->pwm.init();
    drivers->can.initialize();
    drivers->refSerial.initialize();

    drivers->i2c.initialize();
    drivers->i2c.refresh();
    drivers->uart.initialize();


    // Never initialize terminalSerial: it uses the Jetson's UART.



    drivers->leds.set(tap::gpio::Leds::Red, false);
    drivers->bmi088.initialize(1000, 0.0f, 0.000f);
    drivers->bmi088.setTargetTemperature(35.0f);
    drivers->bmi088.setCalibrationSamples(4000);
    drivers->adc1_pa6_init();
    drivers->executeCalibration();
    drivers->recal.setIsFirstCalibrating();
}


static void updateIo(src::Drivers *drivers) {
#ifdef PLATFORM_HOSTED
    tap::motorsim::SimHandler::updateSims();
#endif

    drivers->canRxHandler.pollCanData();
    drivers->refSerial.updateSerial();

    drivers->remote.read();
}

int main() {
    Board::initialize();
    initializeIo(&drivers);
    tap::buzzer::silenceBuzzer(&(drivers.pwm));

    control.initialize();
#ifdef MCB_CAN_BUS_HEALTH
    drivers.canHealth.start(tap::arch::clock::getTimeMilliseconds());
#endif

    tap::arch::PeriodicMilliTimer refreshTimer(1);
    tap::arch::MilliTimeout waitForRobotToStopMoving{};
    waitForRobotToStopMoving.stop();

    while (1) {
        updateIo(&drivers);
        drivers.i2c.refresh();
        drivers.uart.updateSerial();

        if (refreshTimer.execute()) {
            
            
            checkAutoRecalibrate();
            bool goingToRecalibrate = drivers.recal.isForcingRecalibration() || shouldExecuteScheduledRecalibration();
            if(goingToRecalibrate){
                if (!control.isStopped) {
                    control.stopForImuRecal();
                }
                drivers.recal.setIsWaiting();
                drivers.leds.set(tap::gpio::Leds::Blue, true);
                drivers.leds.set(tap::gpio::Leds::Green, true);
                drivers.leds.set(tap::gpio::Leds::Red, false);
                waitForRobotToStopMoving.restart(6000);
            }

            if(waitForRobotToStopMoving.timeRemaining()<1000){
                drivers.recal.setJustBeforeSecondCalibrating();
            }

            if(waitForRobotToStopMoving.isExpired()){
                waitForRobotToStopMoving.stop();
                drivers.recal.setIsSecondCalibrating();
                drivers.leds.set(tap::gpio::Leds::Green, false);
                drivers.executeCalibration();
            }


            drivers.bmi088.periodicIMUUpdate();
            drivers.bmi088.read();

            if (drivers.recal.getIsCalibrating() && drivers.bmi088.getImuState()==tap::communication::sensors::imu::AbstractIMU::ImuState::IMU_CALIBRATED) {
                drivers.recal.setIsDoneCalibrating();
                drivers.leds.set(tap::gpio::Leds::Blue, false);
                if(drivers.recal.isAfterSecondCalibration())
                    control.resumeAfterImuRecal();
            }
            control.updateMapping();
            if(drivers.recal.getIsImuReady()){
                drivers.commandScheduler.run();
                drivers.hitTracker.update();
                control.update();
            }

#ifdef MCB_CAN_BUS_HEALTH
            src::sampleCanBusHealth(drivers);
#endif
            drivers.djiMotorTxHandler.encodeAndSendCanData();
#ifdef MCB_CAN_BUS_HEALTH
            src::reportCanBusHealth(drivers, control.jetson);
#endif
        }
        modm::delay_us(5);
    }

    return 0;
}


