#include "OdoController.hpp"

#include <cmath>
#include <iostream>
#include <string>

#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/motor/dji_motor.hpp"

namespace subsystems {
    using namespace odo;

OdoController::OdoController() {}

float OdoController::calculate(float currentPosition, float currentVelocity, float currentDrivetrainVelocity, float targetPosition, float inputVelocity, float deltaT) {

    estimateState(&currentPosition, &currentVelocity, pastTorque, currentDrivetrainVelocity);

    float positionError = targetPosition - currentPosition;

    while(positionError > PI) {
        positionError -= 2 * PI;
    }
    while (positionError < -PI) {
        positionError += 2 * PI;
    } 

    inputVelocity = std::clamp(inputVelocity, -VELO_MAX / 2, VELO_MAX / 2);
    float targetVelocity = decelProfile(positionError, currentVelocity, inputVelocity, currentDrivetrainVelocity);

    float aMaxTemp = (C + (KB * KT * RATIO * RATIO) / RA + UK * signum(currentDrivetrainVelocity - currentVelocity));
    float maxVelocity = std::min(VELO_MAX, pastTargetVelocity + 1 / J * (aMaxTemp + (VOLT_MAX * KT * RATIO) / RA) * A_SCALE * deltaT);
    float minVelocity = std::max(-VELO_MAX, pastTargetVelocity + 1 / J * (aMaxTemp - (VOLT_MAX * KT * RATIO) / RA) * A_SCALE * deltaT);
    targetVelocity = std::clamp(targetVelocity, minVelocity, maxVelocity);

    float velocityError = targetVelocity - currentVelocity;
    float targetRelativeVelocity = targetVelocity - currentDrivetrainVelocity;
    float targetAcceleration = (targetVelocity - pastTargetVelocity) / deltaT;
    pastTargetVelocity = targetVelocity;

    if (std::abs(pastOutput) < INT_THRESH || velocityError * buildup < 0)
    {
         if (velocityError * buildup < 0) {
        buildup *= (1 - TAKEBACK);
         }
        buildup += velocityError * deltaT;
    }   
    float targetCurrent = std::clamp(KVISC * targetRelativeVelocity + UK * signum(targetRelativeVelocity) + KA * targetAcceleration + KPV * velocityError + KIV * buildup, -20.0f, 20.0f);

    pastOutput = RA * targetCurrent + KV * targetRelativeVelocity;
    pastTorque = targetCurrent*KT;

    return std::clamp(pastOutput, -VOLT_MAX, VOLT_MAX);
}

void OdoController::estimateState(float* theta, float* thetadot, float tLast, float drivetrainVelocity) {
    for (int i = Q_SIZE - 1; i >= 0; i--) {
        odoTorqueHistory[i] = (i > 0) ? odoTorqueHistory[i - 1] : tLast;

        *thetadot += (odoTorqueHistory[i] - C*(*thetadot - drivetrainVelocity) - signum(*thetadot - drivetrainVelocity)) * (DT/ J);

        *theta += *thetadot * DT;
    }
}

float OdoController::decelProfile(float poserror, float thetadot, float thetadotinput, float drivetrainVelocity) {
    float o = 0, o2 = 0;
    float t2 = thetadotinput * thetadotinput;
    float v1 = 0, v2 = 0, v3 = 0, v4 = 0;

    o = (thetadotinput - THETA_DOT_BREAK) / KP + (THETA_DOT_BREAK * THETA_DOT_BREAK - t2) / (2 * A_DECEL);
    o2 = (thetadotinput + THETA_DOT_BREAK) / KP + (t2 - THETA_DOT_BREAK * THETA_DOT_BREAK) / (2 * A_DECEL);

    if (t2 - 2 * A_DECEL * (-poserror - o) >= 0) {
        v1 = std::sqrt(t2 - 2 * A_DECEL * (-poserror - o));
        v2 = -std::sqrt(t2 - 2 * A_DECEL * (-poserror - o));
    }
    if (t2 - 2 * A_DECEL * (poserror + o2) >= 0) {
        v3 = std::sqrt(t2 - 2 * A_DECEL * (poserror + o2));
        v4 = -std::sqrt(t2 - 2 * A_DECEL * (poserror + o2));
    }
    if (std::fabs(poserror) < THETA_DOT_BREAK / KP)
        return (KP + (drivetrainVelocity * poserror > 0 ? KDT : KDT_REV)*drivetrainVelocity) * poserror + thetadotinput;

    if (v3 != 0 && poserror > 0 && thetadot <= 0)
        return v3;
    else if (v2 != 0 && poserror < 0 && thetadot >= 0)
        return v2;
    else if (poserror > 0)
        return v1;
    else
        return v4;
}
}  // namespace subsystems