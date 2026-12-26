#include "PitchController.hpp"

#include <algorithm>
#include <cmath>

namespace subsystems
{
static constexpr float pitchPi = 3.14159265358979323846f;
using namespace pitch;

PitchController::PitchController(const PitchTuning& tuning) : gains(tuning) {}

float PitchController::calculate(float currentPos, float currentVelo, float targetPos, float deltaT)
{
    return calculateWithRate(currentPos, currentVelo, targetPos, (targetPos-pastTarget)/deltaT, deltaT);
}

float PitchController::calculateWithRate(float currentPos, float currentVelo, float targetPos,
                                        float targetRate, float deltaT)
{
    float positionError = std::fmod(targetPos - currentPos + pitchPi, 2 * pitchPi) - pitchPi;  // wrap to [-PI, PI]
    
    float targetVelo = gains.kp * positionError + targetRate;

    // model based motion profile
    float maxVelocity = std::min(VELO_MAX, pastTargetVelo + ACCEL_MAX * deltaT);
    float minVelocity = std::max(-VELO_MAX, pastTargetVelo - ACCEL_MAX * deltaT);
    targetVelo = std::clamp(targetVelo, minVelocity, maxVelocity);

    // velocity controller
    float velocityError = targetVelo - currentVelo;
    pastTargetVelo = targetVelo;

    // integral velocity controller
    if (std::abs(pastOutput) < INT_THRESH || velocityError * buildup < 0)
    {  // saturation detection
        if (velocityError * buildup < 0)
        {                               // overshooting
            buildup *= (1 - TAKEBACK);  // take back not quite half
        }
        else
        {
            buildup += velocityError * deltaT;  // integrate normally
        }
    }
    // calculation for setting target current aka velocity controller
    float targetCurrent = gains.kstatic * signum(targetVelo) + gains.kf + gains.kpv * velocityError + gains.kiv * buildup;

    pastOutput = RA * targetCurrent + KV * targetVelo;
    pastTarget = targetPos;
    return std::clamp(pastOutput, -VOLT_MAX, VOLT_MAX);
}
}  // namespace subsystems
