#pragma once

#include "subsystems/indexer/IndexerSubsystem.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

using namespace tap::communication::serial;
using namespace subsystems;

class PredictedRemainingShotsIndicator : public GraphicsContainer {
public:
    PredictedRemainingShotsIndicator(src::Drivers* drivers, IndexerSubsystem* index) : drivers(drivers), index(index) { addGraphicsObject(&arc); }

    void update() {

        #if defined(HERO)
        int16_t shotsBought = drivers->refWrapper.getBulletsRemaining42();
        #else
        // Opening the hopper stands for a reload: the RFID is unreliable.
        if (drivers->remote.keyPressed(Remote::Key::Z)) {
            arc.color = UISubsystem::Color::WHITE;
            shotsAtLastReload = index->getTotalNumBallsShot();
        }
        int16_t shotsBought = drivers->refWrapper.getBulletsRemaining17();
        #endif

        float shotsShot = index->getTotalNumBallsShot() - shotsAtLastReload;


        float maxShots = FILLED_NUM_SHOTS;
        if(drivers->refWrapper.is1v1()){
            maxShots = MAX_SHOTS_1v1;
        }

        if (shotsBought < 0) {
            arc.setLower((maxShots - shotsShot)/maxShots);
            arc.setHigher((maxShots - shotsShot - shotsBought)/maxShots);
            arc.color = UISubsystem::Color::PINK;
        } else {
            arc.setHigher((maxShots - shotsShot)/maxShots);
            arc.setLower((maxShots - shotsShot - shotsBought)/maxShots);
            arc.color = UISubsystem::Color::GREEN;
        }

    }

private:
    src::Drivers* drivers;
    IndexerSubsystem* index;

    #if defined(HERO)
    static constexpr int FILLED_NUM_SHOTS = 74; 
    #else
    static constexpr int FILLED_NUM_SHOTS = 729; 
    #endif

    static constexpr int MAX_SHOTS_1v1 = 200;
    float shotsAtLastReload = 0;

    LargeCenteredArc arc{false, 0};
};