#pragma once
#include "PitchControllerConstants.hpp"

namespace subsystems
{
// Gains; the defaults are the robot's constants. The control sim passes others
// to compare tunings (README.md#control-sim).
struct PitchTuning
{
    float kp = pitch::KP, kpv = pitch::KPV, kiv = pitch::KIV;
    float kstatic = pitch::KSTATIC, kf = pitch::KF;
};

class PitchController
{
public:
    explicit PitchController(const PitchTuning& tuning = {});
    //~PitchController();
    float calculate(float currentPosition, float currentVelocity, float targetPosition, float deltaT);
    float calculateWithRate(float currentPosition, float currentVelocity, float targetPosition,
                            float targetVelocity, float deltaT);

    void clearBuildup() { buildup = 0; pastTargetVelo = 0; pastOutput = 0;};
    
    int signum(float num) { return (num > 0) ? 1 : ((num < 0) ? -1 : 0); }


private:
    PitchTuning gains;
    // START getters and setters
    float pastTarget = 0;
    float buildup = 0;
    float pastTargetVelo = 0;
    float pastOutput = 0;

};
}  // namespace subsystems
