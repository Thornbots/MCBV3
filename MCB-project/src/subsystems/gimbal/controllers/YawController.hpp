#pragma once
#include "YawControllerConstants.hpp"

namespace subsystems {
// Gains and model inertia; the defaults are the robot's constants. The control
// sim passes others to compare tunings (README.md#control-sim). `::` because the
// chassis constants reuse these names inside this namespace.
struct YawTuning {
    float kp = ::KP, kpv = ::KPV, kiv = ::KIV;
    float j = ::J;
    float ivMax = ::IV_LIMIT;
    float twistDamping = ::TWIST_DAMPING, twistHz = ::TWIST_HZ, twistMax = ::TWIST_MAX;
};

class YawController {
public:
    float torqueHistory[Q_SIZE]{};
    explicit YawController(const YawTuning& tuning = {});
    //~YawController();
    void estimateState(float *theta, float *thetadot, float tLast, float drivetrainVelocity);
    float calculate(float currentPosition, float currentVelocity, float currentDrivetrainVelocity, float targetPosition, float inputVelocity, float deltaT);

    void estimateYawPos(float& currentPosition, float& currentVelocity, float currentDrivetrainVelocity);

    void clearBuildup() {
        buildup = 0;
        pastTargetVelocity = 0;
        pastOutput = 0;
        pastTorque = 0;
        twistStarted = false;
        for (int i = 0; i < Q_SIZE; i++) {
            torqueHistory[i] = 0;
        }
    };

    float estimatedPosition = 0;

private:
    YawTuning gains;
    float aDecel, ka;  // follow the model inertia
    // START getters and setters
    float buildup = 0;
    float pastTargetVelocity = 0;
    float pastOutput = 0;
    float pastTorque = 0;
    float slowDrivetrain = 0;
    bool twistStarted = false;
    int signum(float num) { return (num > 0) ? 1 : ((num < 0) ? -1 : 0); }

    // How much faster the head turns than its motor, from the gears' play and give.
    float twistRate(float drivetrainVelocity, float deltaT);
    float decelProfile(float poserror, float thetadot, float thetadotinput, float drivetrainVelocity);

public:
    // Physical constants
};
}  // namespace subsystems
