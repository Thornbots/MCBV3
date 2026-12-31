#pragma once
#include <cmath>
#include <iostream>
#include <string>

#include "util/Pose2d.hpp"

namespace subsystems {
// Rotate by +angle from local to inertial, by -angle from inertial to local.
class ChassisController {
private:

    float dotThetaBeyblade = 0;
    float dotThetaGain = 0;

    float signum(float num) { return (num > 0) ? 1 : ((num < 0) ? -1 : 0); }

    float clamp(float num, float min, float max) { return std::min(std::max(num, min), max); }

    float sawtooth(__attribute__((unused)) float freq, float amplitude) {
        return amplitude;
    }

    

    Pose2d lastVelWorld{}, accumForceLocal{};
    Vector2d positionIntegral;
    

public:
#ifdef MCB_HOSTED
    Pose2d hostedTargetVelocity{};
#endif
    Pose2d estPosWorld{}, estVelWorld{}, lastForceLocal{};
    float *targetVelocityHistory;
    Pose2d *forceHistory;
    float *targetVelocityMagnitudeHistory;

    ChassisController();

    ~ChassisController();
    void calculate(Pose2d targetVelLocal, float powerLimit, float angle, float motorVelocity[4], float motorCurrent[4], bool throttle);

    void resetPositionIntegral();

    void followPosition(Vector2d targetPosition, Pose2d currentPosition, Pose2d inputVelocity, float powerLimit, float angle, float motorVelocity[4], float motorCurrent[4]);

    float calculateBeybladeVelocity(float bb_freq, float bb_amp, Pose2d TargetVelocity);

    void estimateState(Pose2d inputForces, Pose2d *eLocalVel, Pose2d *eInertialVel, Pose2d *eInertialPos);

    void calculateFeedForward(float estimatedMotorVelocity[4], float V_m_FF[4], float I_m_FF[4]);

    void velocityControl(Pose2d inputLocalVel, Vector2d estInertialVel, Pose2d estLocalVel, Vector2d lastInertialForce, Pose2d *reqLocalForce);

    void calculateTractionLimiting(Pose2d localForce, Pose2d *limitedForce, float thetaDotDes);

    void calculatePowerLimiting(float powerLimit, float V_m_FF[4], float I_m_FF[4], float T_req_m[4], float T_req_m2[4], float thetaDotEst, float thetaDotDes);

    float *multiplyMatrices(int rows1, int cols1, const float **mat1, float *mat2, float *result) {
        for (int i = 0; i < rows1; i++) {
            result[i] = 0.0f;
            for (int j = 0; j < cols1; j++) {
                result[i] += mat1[i][j] * mat2[j];
            }
        }
        return result;
    }


};

}  // namespace subsystems
