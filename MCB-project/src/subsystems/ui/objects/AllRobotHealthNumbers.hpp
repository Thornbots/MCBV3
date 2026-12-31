#pragma once

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

using namespace subsystems;

class AllRobotHealthNumbers : public GraphicsContainer {
public:
    AllRobotHealthNumbers(src::Drivers* drivers) : drivers(drivers) {
        for(int i=0; i<6; i++){
            numbers[i].y = Y_POSITION;
            numbers[i].height = LINE_HEIGHT;
            numbers[i].thickness = 3;
            this->addGraphicsObject(numbers + i);

            expirationTimeouts[i].stop();
            canTakeDamage[i] = false;
        }
    }


    void update() {
        numbers[0].integer = drivers->refWrapper.getRedSentryHp();
        numbers[1].integer = drivers->refWrapper.getRedStandardHp();
        numbers[2].integer = drivers->refWrapper.getRedHeroHp();

        numbers[3].integer = drivers->refWrapper.getBlueHeroHp();
        numbers[4].integer = drivers->refWrapper.getBlueStandardHp();
        numbers[5].integer = drivers->refWrapper.getBlueSentryHp();


        if(drivers->refWrapper.inCountdown()){

            uint16_t x_i = INITIAL_X_OFFSET;
            uint16_t x_j = UISubsystem::SCREEN_WIDTH - INITIAL_X_OFFSET;
            for(int i=0; i<3; i++){
                int j = 5-i;

                bool iIsHidden = numbers[i].integer == 0;
                bool jIsHidden = numbers[j].integer == 0;

                numbers[i].setHidden(iIsHidden);
                numbers[j].setHidden(jIsHidden);

                centerXs[i] = x_i;
                centerXs[j] = x_j;
                if(!iIsHidden){
                    x_i+=SUBSEQUENT_X_OFFSET;
                    canTakeDamage[i] = true;
                }
                if(!jIsHidden){
                    x_j-=SUBSEQUENT_X_OFFSET;
                    canTakeDamage[j] = true;
                }
            }
        }

        for(int i=0; i<3; i++){
            numbers[i].color = UISubsystem::Color::PINK;
            numbers[i+3].color = UISubsystem::Color::CYAN;
        }

        for(int i=0; i<6; i++){
            if(drivers->refWrapper.getId() == ids[i])
                numbers[i].color = UISubsystem::Color::RED_AND_BLUE;

            numbers[i].calculateNumbers();
            numbers[i].x = centerXs[i] - numbers[i].width/2;


            if(numbers[i].integer==0 && canTakeDamage[i]){
                canTakeDamage[i] = false;
            }



            if (expirationTimeouts[i].isExpired()) {
                expirationTimeouts[i].stop();
                canTakeDamage[i] = true;
            }

            if(!canTakeDamage[i]){
                if(numbers[i].integer==0){
                    numbers[i].color = UISubsystem::Color::BLACK;
                } else {
                    if(expirationTimeouts[i].isStopped()) {
                        expirationTimeouts[i].restart(INVINICIBLE_TIME);
                    } else {
                        numbers[i].color = UISubsystem::Color::GREEN;
                    }
                }
            }

        }
    }

private:
    src::Drivers* drivers;

    static constexpr uint16_t Y_POSITION = 850;
    static constexpr uint16_t LINE_HEIGHT = 20;

    static constexpr uint16_t INITIAL_X_OFFSET = 180;
    static constexpr uint16_t SUBSEQUENT_X_OFFSET = 120;

    static constexpr uint32_t INVINICIBLE_TIME = 10000; // ms

    // Red sentry, red standard 3, red hero, blue hero, blue standard 3, blue sentry.
    tap::arch::MilliTimeout expirationTimeouts[6];
    bool canTakeDamage[6];
    RefSerialData::RobotId ids[6] = {RefSerialData::RobotId::RED_SENTINEL, RefSerialData::RobotId::RED_SOLDIER_1, RefSerialData::RobotId::RED_HERO, RefSerialData::RobotId::BLUE_HERO, RefSerialData::RobotId::BLUE_SOLDIER_1, RefSerialData::RobotId::BLUE_SENTINEL};
    IntegerGraphic numbers[6];

    uint16_t centerXs[6];
};