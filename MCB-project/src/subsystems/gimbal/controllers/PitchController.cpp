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
    float positionError = std::fmod(targetPos - currentPos + pitchPi, 2 * pitchPi) - pitchPi;
    
    float targetVelo = gains.kp * positionError + targetRate;

    float maxVelocity = std::min(VELO_MAX, pastTargetVelo + ACCEL_MAX * deltaT);
    float minVelocity = std::max(-VELO_MAX, pastTargetVelo - ACCEL_MAX * deltaT);
    targetVelo = std::clamp(targetVelo, minVelocity, maxVelocity);

    float velocityError = targetVelo - currentVelo;
    pastTargetVelo = targetVelo;

    if (std::abs(pastOutput) < INT_THRESH || velocityError * buildup < 0)
    {
        if (velocityError * buildup < 0)
        {
            buildup *= (1 - TAKEBACK);
        }
        else
        {
            buildup += velocityError * deltaT;
        }
    }
    float targetCurrent = gains.kstatic * signum(targetVelo) + gains.kf + gains.kpv * velocityError + gains.kiv * buildup;

    pastOutput = RA * targetCurrent + KV * targetVelo;
    pastTarget = targetPos;
    return std::clamp(pastOutput, -VOLT_MAX, VOLT_MAX);
}
}  // namespace subsystems
