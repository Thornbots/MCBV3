#include "YawController.hpp"

#include <cmath>
#include <algorithm>
#include <iostream>
#include <string>


namespace subsystems {
constexpr float yawPi = 3.14159265358979323846f;
YawController::YawController(const YawTuning& tuning)
    : gains(tuning), aDecel(A_DECEL * J / tuning.j), ka(tuning.j / (KT * RATIO)) {}

float YawController::calculate(float currentPosition, float currentVelocity, float currentDrivetrainVelocity, float targetPosition, float inputVelocity, float deltaT) {
    const float twist = twistRate(currentDrivetrainVelocity, deltaT);
    estimateYawPos(currentPosition, currentVelocity, currentDrivetrainVelocity); //move to gimbalsubsystem's refresh for jetson to have a yaw value when remote is off
    // float positionError = std::fmod(targetPosition - currentPosition + PI, 2 * PI) - PI;  // wrap to [-PI, PI]
    float positionError = targetPosition - currentPosition;  // wrap to [-PI, PI]

    while(positionError > yawPi) {
        positionError -= 2 * yawPi;
    }
    while (positionError < -yawPi) {
        positionError += 2 * yawPi;
    } 

    //float choiceKDT = currentDrivetrainVelocity * positionError > 0 ? KDT : KDT_REV;  // check if turret is fighting drivetrain;
    inputVelocity = std::clamp(inputVelocity, -VELO_MAX / 2, VELO_MAX / 2);
    // float targetVelocity = (KP + signum(currentDrivetrainVelocity) * choiceKDT) * positionError + inputVelocity;
    float targetVelocity = decelProfile(positionError, currentVelocity, inputVelocity, currentDrivetrainVelocity);

    // experimental

    // model based motion profile
    float frictionTorque = (C * (currentDrivetrainVelocity - currentVelocity) + UK * signum(currentDrivetrainVelocity - currentVelocity));
    float backEMF = KB*RATIO * (currentDrivetrainVelocity - currentVelocity);
    float maxVelocity = std::min(VELO_MAX, 
        pastTargetVelocity + 1 / gains.j * (frictionTorque 
            + std::min(std::max((backEMF + VOLT_MAX ) / RA, -CURRENT_MAX), CURRENT_MAX) //current from applied voltage, clamped to current max
         * KT * RATIO) * A_SCALE * deltaT);
    float minVelocity = std::max(-VELO_MAX, 
        pastTargetVelocity + 1 / gains.j * (frictionTorque 
            + std::min(std::max((backEMF - VOLT_MAX ) / RA, -CURRENT_MAX), CURRENT_MAX)
         * KT * RATIO) * A_SCALE * deltaT);
    targetVelocity = std::clamp(targetVelocity, minVelocity, maxVelocity);

    // velocity controller
    // Feed back part of the motor's own rate: the gyro only sees the head, on the far side
    // of the gear play, too late to damp the motor crossing it.
    float velocityError = targetVelocity - currentVelocity + gains.twistDamping * twist;
    float targetRelativeVelocity = targetVelocity - currentDrivetrainVelocity;
    float targetAcceleration = (targetVelocity - pastTargetVelocity) / deltaT;
    pastTargetVelocity = targetVelocity;

    // integral velocity controller
    if (std::abs(pastOutput) < INT_THRESH || velocityError * buildup < 0)  // signs are opposite
    {                                                                 // saturation detection
         if (velocityError * buildup < 0) {                              // overshooting
        buildup *= (1 - TAKEBACK);  // take back not quite half
         }
        buildup += velocityError * deltaT;  // integrate normally
        buildup = std::clamp(buildup, -gains.ivMax, gains.ivMax);
    }   
    // calculation for setting target current aka velocity controller
    float targetCurrent = std::clamp(KVISC * targetRelativeVelocity + UK * signum(targetRelativeVelocity) + ka * targetAcceleration + gains.kpv * velocityError + gains.kiv * buildup, -20.0f, 20.0f);

    pastOutput = RA * targetCurrent + KV * targetRelativeVelocity;
    pastTorque = targetCurrent * KT * RATIO;

#if defined(ENGINEER)
    return std::clamp(pastOutput, -VOLT_MAX, VOLT_MAX);
#else
    return 0.8192f * targetCurrent;
#endif
}

// The drivetrain velocity is gyro minus motor rate: chassis spin plus this. Spin changes
// slowly, so high-pass it out, and clamp what a spin reset still leaks through.
float YawController::twistRate(float drivetrainVelocity, float deltaT) {
    if (!twistStarted) {
        slowDrivetrain = drivetrainVelocity;
        twistStarted = true;
    }
    slowDrivetrain += (drivetrainVelocity - slowDrivetrain) * std::min(1.0f, 2 * yawPi * gains.twistHz * deltaT);
    return std::clamp(drivetrainVelocity - slowDrivetrain, -gains.twistMax, gains.twistMax);
}

void YawController::estimateYawPos(float& currentPosition, float& currentVelocity, float currentDrivetrainVelocity) {
    estimateState(&currentPosition, &currentVelocity, pastTorque, currentDrivetrainVelocity);

    estimatedPosition = currentPosition;
}

void YawController::estimateState(float* theta, float* thetadot, float tLast, float drivetrainVelocity) {
    // For each historical value of Fx, Fy, Tz, calculate the estimates
    for (int i = Q_SIZE - 1; i >= 0; i--) {
        // // Store the current values in the history
        // load in new value if i is not > 0
        // forcehistory[Q_SIZE-1] gets kicked out every method call
        torqueHistory[i] = (i > 0) ? torqueHistory[i - 1] : tLast;

        // Estimated angular velocity (theta_dot)
        *thetadot += (torqueHistory[i] - C*(*thetadot - drivetrainVelocity) - UK * signum(*thetadot - drivetrainVelocity)) * (DT / gains.j);

        // Update velocity
        *theta += *thetadot * DT;
    }
}

float YawController::decelProfile(float poserror, float thetadot, float thetadotinput, float drivetrainVelocity) {
    float o = 0, o2 = 0;  // offsets
    float t2 = thetadotinput * thetadotinput;
    float v1 = 0, v2 = 0, v3 = 0, v4 = 0;

    o = (thetadotinput - THETA_DOT_BREAK) / gains.kp + (THETA_DOT_BREAK * THETA_DOT_BREAK - t2) / (2 * aDecel);
    o2 = (thetadotinput + THETA_DOT_BREAK) / gains.kp + (t2 - THETA_DOT_BREAK * THETA_DOT_BREAK) / (2 * aDecel);

    if (t2 - 2 * aDecel * (-poserror - o) >= 0) {
        v1 = std::sqrt(t2 - 2 * aDecel * (-poserror - o));   // Positive left
        v2 = -std::sqrt(t2 - 2 * aDecel * (-poserror - o));  // Negative left
    }
    if (t2 - 2 * aDecel * (poserror + o2) >= 0) {
        v3 = std::sqrt(t2 - 2 * aDecel * (poserror + o2));   // Positive right
        v4 = -std::sqrt(t2 - 2 * aDecel * (poserror + o2));  // Negative right
    }
    if (std::fabs(poserror) < THETA_DOT_BREAK / gains.kp)  // std::fabs(thetadot - thetadotinput) < THETA_DOT_BREAK)
        return (gains.kp + (drivetrainVelocity * poserror > 0 ? KDT : KDT_REV)*drivetrainVelocity) * poserror + thetadotinput;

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
