#pragma once
#include <optional>
#include <random>

#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/communication/sensors/buzzer/buzzer.hpp"
#include "tap/communication/serial/remote.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"

#include "controllers/AngleSetpointRate.hpp"
#include "controllers/PitchController.hpp"
#include "controllers/YawController.hpp"

#include "GimbalSubsystemConstants.hpp"
#include "util/BaseTilt.hpp"
#include "drivers.hpp"

namespace subsystems {

class GimbalSubsystem : public tap::control::Subsystem {
private:
    src::Drivers* drivers;
    tap::motor::DjiMotor* motorYaw;
    tap::motor::DjiMotor* motorPitch;

    YawController yawController;
    PitchController pitchController;
    AngleSetpointRate absoluteYawRate;
    void applyYawSetpoint(float changeInTargetYaw, float targetPitch, float targetYawRate);

    float pitchMotorVoltage = 0, yawMotorVoltage = 0;
    float pitchAngle = 0.0;
    float SetPitchOffsettoEXACTLYthisNumberWhenTheHeadisHeldFlat = 0.0;
    float driveTrainAngularVelocity, yawAngularVelocity, yawAngleRelativeWorld = 0.0;
    float gimbalPitchAngleRelativeWorld = 0, gimbalPitchAngularVelocity = 0;
    float holdTilt = 0, holdTiltRate = 0;  // rad, rad/s
#if defined(SENTRY)
    BaseTilt baseTilt{IMU_BARREL_FORWARD, PITCH_UP_SIGN, BASE_TILT};
#endif
    float yawEncoderCache = 0;
    float driveTrainEncoder = 0.0;
    float stickAccumulator = 0, targetYawAngleWorld = 0, targetDTVelocityWorld = 0;

    std::mt19937 gen{std::mt19937::default_seed};
    std::uniform_int_distribution<int> distYaw;
    std::uniform_int_distribution<int> distPitch;
    float prevTargetPitch = 0;
    bool wasYawMotorOffline = true;
#if defined(HERO) || defined(INFANTRY)
    bool yawZeroed = false;
#endif
#ifdef MCB_HOSTED
    float hostedYawRotorBias = 0;
    bool hostedYawHomed = false;
#endif

public:
    GimbalSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* yaw, tap::motor::DjiMotor* pitch);

    void initialize();

    void refresh() override;

    void updateMotors(float changeInTargetYaw, float targetPitch);

    // World pitch, positive down, before base-tilt compensation.
    float getPrevTargetPitch();
    void setPrevTargetPitch(float value);

#ifdef MCB_HOSTED
    float getHostedTargetYaw() const { return targetYawAngleWorld; }
#endif

    void stopMotors();

    // Resets the IMU yaw target after a recalibration; leaves the yaw encoder zero alone.
    void reZeroYaw();

    float getYawEncoderValue();

    float getPitchEncoderValue();

    float getYawVel();
    float getPitchVel();

    float getYawAngleRelativeWorld();

    void clearBuildup();

    bool isYawMotorOnline();

    // World pitch and rate, positive down.
    void setAngles(float yawAngle, float pitchAngle);
    void setAnglesWithRates(float yaw, float pitch, float yawRate, float pitchRate);
    float getWorldYawRate() const { return yawAngularVelocity; }
    // IMU yaw advanced by the IMU latency: the head's yaw now, not when it was sampled.
    float getCurrentImuYaw() const { return yawAngleRelativeWorld + yawAngularVelocity * lat; }
    float getAimPitch();
    float getAimPitchRate();

private:
    int getPitchVoltage(float targetAngle, float pitchAngleRelativeGimbal, float pitchAngularVelocity, float dt,
                        std::optional<float> targetRate = std::nullopt);
    float toEncoderPitch(float worldPitch) const;
    float getPitchJointRate();
    int getYawVoltage(float driveTrainAngularVelocity, float yawAngleRelativeWorld, float yawAngularVelocity, float desiredAngleWorld, float inputVel, float dt);

    void resetEncoderIfGainPower();
    void resetYawEncoder();
};
}  // namespace subsystems
