#include "ChassisController.hpp"
#include <algorithm>
#include "ChassisControllerConstants.hpp"

#include <cmath>
#include <iostream>
#include <string>

namespace subsystems {
ChassisController::ChassisController() {
    targetVelocityHistory = new float[Q_SIZE]{};
    forceHistory = new Pose2d[Q_SIZE];
    targetVelocityMagnitudeHistory = new float[BBQ_SIZE]{};
    positionIntegral = Vector2d(0, 0);
}

ChassisController::~ChassisController() {
    delete[] targetVelocityHistory;
    delete[] forceHistory;
    delete[] targetVelocityMagnitudeHistory;
}


void ChassisController::estimateState(Pose2d inputForces, Pose2d* estVelLocal, Pose2d* estVelWorld, Pose2d* estPosWorld) {
    for (int i = Q_SIZE - 1; i >= 0; i--) {
        forceHistory[i] = (i > 0) ? forceHistory[i - 1] : inputForces;

        estVelWorld->orientation() += forceHistory[i].getRotation() * (DT / J_EFFECTIVE);

        estPosWorld->orientation() += estVelWorld->getRotation() * DT;

        estVelWorld->vec() += (forceHistory[i].rotate(estPosWorld->getRotation()) * (DT / M_EFFECTIVE));

        *estPosWorld += *estVelWorld * DT;
    }

    *estVelLocal = estVelWorld->rotate(-estPosWorld->getRotation());
}

float ChassisController::calculateBeybladeVelocity(float, float, Pose2d TargetVelocity) {
        float velmagMax = 0;
    for (int i = 0; i < BBQ_SIZE-1; i++) {
        targetVelocityMagnitudeHistory[i] = (i < (BBQ_SIZE - 2)) ? targetVelocityMagnitudeHistory[i + 1] : TargetVelocity.magnitude();
        velmagMax = std::max(velmagMax, targetVelocityMagnitudeHistory[i]);
    }
    if (TargetVelocity.getRotation() < BBterm1 - 2) return TargetVelocity.getRotation(); // slow turns come from a position controller

    return std::min(std::clamp(BBterm1 + BBterm2 * velmagMax + BBterm3 * velmagMax * velmagMax, 0.0f, BBmax), TargetVelocity.getRotation());
}

void ChassisController::velocityControl(Pose2d inputVelLocal, Vector2d estVelWorld, Pose2d estVelLocal, Vector2d lastForceWorld, Pose2d* reqForceLocal) {
    Vector2d estForceInertial = (estVelWorld - lastVelWorld) * (M_EFFECTIVE / DT);

    Vector2d errForceInertial = (lastForceWorld - estForceInertial);

    accumForceLocal += (errForceInertial - accumForceLocal) * KI_V * DT;

    accumForceLocal = accumForceLocal.clamp(MIN_FORCE, MAX_FORCE);

    *reqForceLocal = Pose2d((inputVelLocal .getX() - estVelLocal.getX()) * KP_V_XY, (inputVelLocal .getY() - estVelLocal.getY()) * KP_V_XY,  std::clamp((inputVelLocal .getRotation() - estVelLocal.getRotation()) * KP_V_ROT, -maxTorqueZ, maxTorqueZ));

    lastVelWorld = estVelWorld;
}

void ChassisController::calculateFeedForward(float estimatedMotorVelocity[4], float V_m_FF[4], float I_m_FF[4]) {
    float vel;
    for (int i = 0; i < 4; ++i) {
        vel = estimatedMotorVelocity[i];
        V_m_FF[i] = K_V * vel;
        I_m_FF[i] = K_VIS * vel + K_S * signum(vel);
    }
}
float motorTorque[4], forceArr[3], F_lat[4];
void ChassisController::calculateTractionLimiting(Pose2d localForce, Pose2d* limitedForce, float thetaDotDes) {

    multiplyMatrices(4, 3, forceInverseKinematics, localForce.toArray(forceArr), motorTorque);

    float largest = motorTorque[0];

    for (int i = 1; i < 4; i++) {
        if (thetaDotDes > 0) {
            largest = std::max(largest, motorTorque[i]);
        } else {
            largest = std::min(largest, motorTorque[i]);
        }
    }

    largest = std::fabs(largest);

    float F_too_much = std::max(std::fabs(largest) - F_MAX / 4  , 0.0f);

    float T_req = localForce.getRotation();

    float T_req_throttled = signum(T_req) * std::min(std::fabs(T_req), 2 * TRACKWIDTH * std::max(std::abs(T_req) / (2 * TRACKWIDTH) - F_too_much, F_MIN_T));

    forceArr[2] = 0;
    multiplyMatrices(4, 3, forceInverseKinematics, forceArr, F_lat);

    largest = std::fabs(F_lat[0]);

    for (int i = 1; i < 4; i++) {
        if (std::fabs(F_lat[i]) > largest) {
            largest = std::fabs(F_lat[i]);
        }
    }
    *limitedForce = localForce;

    *limitedForce = Pose2d(limitedForce->getX(), limitedForce->getY(), T_req_throttled);
}

void ChassisController::calculatePowerLimiting(float powerLimit, float V_m_FF[4], float I_m_FF[4], float T_req_m[4], float T_req_m2[4], float, float) {
    float aSum = 0, bSumFirst = 0, bSumSecond = 0, cSumFirst = 0, cSumSecond = 0;
    for (int i = 0; i < 4; i++) {
        aSum += TREQSCALE * TREQSCALE * T_req_m[i] * T_req_m[i];
        bSumFirst += TREQSCALE * I_m_FF[i] * T_req_m[i];
        bSumSecond += TREQSCALE * V_m_FF[i] * T_req_m[i];
        cSumFirst += I_m_FF[i] * I_m_FF[i];
        cSumSecond += I_m_FF[i] * V_m_FF[i];
    }

    float a = (RA / (KT * KT)) * aSum;
    float b = ((2 * RA) / KT) * bSumFirst + (1 / KT) * bSumSecond;
    float c = RA * cSumFirst + cSumSecond - powerLimit*(P_FOS) + P_IDLE;

    float s_scaling = 1.0f;
    if(a > 0 && b * b - 4 * a * c > 0) s_scaling =  clamp((-b + std::sqrt(b * b - 4 * a * c)) / (2 * a), 0.0f, 1.0f);

    for (int i = 0; i < 4; ++i) {
        T_req_m2[i] = s_scaling * T_req_m[i];
    }
}

void ChassisController::resetPositionIntegral()
{
    positionIntegral = Vector2d(0, 0);
}
void ChassisController::followPosition(Vector2d targetPosition, Pose2d currentPosition, Pose2d inputVelocity, float powerLimit, float angle, float motorVelocity[4], float motorCurrent[4]){
    positionIntegral = positionIntegral + (targetPosition - currentPosition.vec())*KI * DT;
    Vector2d controlEffort = (targetPosition - currentPosition.vec()) * KP + positionIntegral;
    


    float normMagnitude = std::max(controlEffort.magnitude()/MAX_POS_VEL, 1.0f);

    Pose2d targetVelocity = inputVelocity + controlEffort * (1/normMagnitude);

    // Positions are REP-105 (x forward, y left); the chassis frame below is x right, y forward
    targetVelocity = Pose2d(-targetVelocity.getY(), targetVelocity.getX(), targetVelocity.getRotation());

    calculate(targetVelocity.rotate(currentPosition.getRotation()), powerLimit, angle, motorVelocity, motorCurrent, false);
}
float estVelArr[3], estMotorArr[4];


void ChassisController::calculate(Pose2d targetVelLocal, float powerLimit, float angle, float motorVelocity[4], float motorCurrent[4], bool throttle) {
    multiplyMatrices(3, 4, forwardKinematics, motorVelocity, estVelArr);
    Pose2d estVelLocal(estVelArr);

    estPosWorld.orientation() = angle;

    estVelWorld = estVelLocal.rotate(angle);

    estimateState(lastForceLocal, &estVelLocal, &estVelWorld, &estPosWorld);

    estVelLocal.toArray(estVelArr);

    multiplyMatrices(4, 3, inverseKinematics, estVelArr, estMotorArr);

    float V_m_FF[4], I_m_FF[4];

    calculateFeedForward(estMotorArr, V_m_FF, I_m_FF);

    Pose2d lastForceWorld = lastForceLocal.rotate(estPosWorld.getRotation());

    Pose2d forceLocal;

    targetVelLocal = Pose2d(targetVelLocal.getX(), targetVelLocal.getY(), calculateBeybladeVelocity(0, 0, targetVelLocal));
#ifdef MCB_HOSTED
    hostedTargetVelocity = targetVelLocal;
#endif
    velocityControl(targetVelLocal, estVelWorld, estVelLocal, lastForceWorld, &forceLocal);

    Pose2d forceTimes = forceLocal * (R_WHEEL / GEAR_RATIO);
    
    forceTimes.toArray(forceArr);

    multiplyMatrices(4, 3, forceInverseKinematics, forceArr, estMotorArr);

    calculatePowerLimiting(powerLimit, V_m_FF, I_m_FF, estMotorArr, estMotorArr, estVelLocal.getRotation(), targetVelLocal.getRotation());

    lastForceLocal = Pose2d(multiplyMatrices(3, 4, forceKinematics, estMotorArr, forceArr));

    
    if (!throttle) {
    for (int i = 0; i < 4; i++) {
        
        motorCurrent[i] = estMotorArr[i] / KT + I_m_FF[i];
    }}
    else {
        for (int i = 0; i < 4; i++) {
        
            motorCurrent[i] = estMotorArr[i] / KT;
        
    }}
    
}

}  // namespace subsystems
