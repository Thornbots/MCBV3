#pragma once

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

using namespace subsystems;

class HitRing : public GraphicsContainer {
public:
    HitRing(src::Drivers* drivers, GimbalSubsystem* gimbal) : drivers(drivers), gimbal(gimbal) {
        for (int i = 0; i < NUM_HISTORY; i++) {
            rings[i].width = STARTING_SIZE + SIZE_INCREMENT * i;
            rings[i].height = rings[i].width;
            rings[i].cx = UISubsystem::HALF_SCREEN_WIDTH;
            rings[i].cy = UISubsystem::HALF_SCREEN_HEIGHT;
            expirationTimeouts[i].stop();
            this->addGraphicsObject(rings + i);
            rings[i].hide();
            rings[i].thickness = THICKNESS;
        }
    }

    void update() {
        const float headWorldYaw = drivers->bmi088.getYaw();

        bool allSlotsUnused = true;
        for (int i = 0; i < NUM_HISTORY; i++) {
            if (expirationTimeouts[i].isStopped()) continue;

            if (expirationTimeouts[i].timeRemaining() - EXPIRATION_TIME > RECENT_TIME) {
                rings[i].color = UISubsystem::Color::PURPLISH_RED;
            }

            if (expirationTimeouts[i].isExpired()) {
                rings[i].hide();
                expirationTimeouts[i].stop();
            } else {
                allSlotsUnused = false;

                updateRing(i, headWorldYaw);
            }
        }

        if (allSlotsUnused) nextIndex = 0;

        if (drivers->hitTracker.didHitThisControlCycle()) {
            hitOrientations[nextIndex] = drivers->hitTracker.getHitOrientation();
            rings[nextIndex].show();
            expirationTimeouts[nextIndex].restart(RECENT_TIME + EXPIRATION_TIME);
            rings[nextIndex].color = UISubsystem::Color::WHITE;
            updateRing(nextIndex, headWorldYaw);

            nextIndex++;
            if (nextIndex == NUM_HISTORY) nextIndex = 0;

            previousHp = drivers->hitTracker.previousHp;
        }
    }


    
    static constexpr float PLACEHOLDER_ANGLE = 123;

private:
    src::Drivers* drivers;
    GimbalSubsystem* gimbal;

    uint16_t previousHp;

    static constexpr uint16_t THICKNESS = 10;
    static constexpr uint16_t ARC_LEN = 10;         // degrees
    static constexpr uint16_t STARTING_SIZE = 180;
    static constexpr uint16_t SIZE_INCREMENT = 15;


#if defined(SENTRY)
    static constexpr int NUM_HISTORY = 1;
#else
    static constexpr int NUM_HISTORY = 3;
#endif
    static constexpr uint32_t RECENT_TIME = 500;       // ms
    static constexpr uint32_t EXPIRATION_TIME = 5000;  // ms

    Arc rings[NUM_HISTORY];
    int nextIndex = 0;
    tap::arch::MilliTimeout expirationTimeouts[NUM_HISTORY];

    // World yaw, rad.
    float hitOrientations[NUM_HISTORY];

    void updateRing(int i, float headWorldYaw) {
        rings[i].startAngle = hit_orientation::ringStartDegrees(hitOrientations[i], headWorldYaw, ARC_LEN);
        rings[i].endAngle = rings[i].startAngle + ARC_LEN;
    }
};
