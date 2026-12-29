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
private:  // Private Variables
    src::Drivers* drivers;
    // TODO: Check all motor ID's, and verify indexers and flywheels are in the correct direction
    tap::motor::DjiMotor* motorYaw;
    tap::motor::DjiMotor* motorPitch;

    YawController yawController;  // default constructor
    PitchController pitchController;
    AngleSetpointRate absoluteYawRate;
    void applyYawSetpoint(float changeInTargetYaw, float targetPitch, float targetYawRate);

    float pitchMotorVoltage = 0, yawMotorVoltage = 0;
    float pitchAngle = 0.0;
    float SetPitchOffsettoEXACTLYthisNumberWhenTheHeadisHeldFlat = 0.0;
    float driveTrainAngularVelocity, yawAngularVelocity, yawAngleRelativeWorld = 0.0;
    float gimbalPitchAngleRelativeWorld = 0, gimbalPitchAngularVelocity = 0;
    float holdTilt = 0, holdTiltRate = 0;  // what chicken mode subtracts; limited on the sentry
#if defined(SENTRY)
    BaseTilt baseTilt{IMU_BARREL_FORWARD, PITCH_UP_SIGN, BASE_TILT};
#endif
    float yawEncoderCache = 0;
    float driveTrainEncoder = 0.0;
    float stickAccumulator = 0, targetYawAngleWorld = 0, targetDTVelocityWorld = 0;

    // for sysid
    std::mt19937 gen{std::mt19937::default_seed};
    std::uniform_int_distribution<int> distYaw;
    std::uniform_int_distribution<int> distPitch;
    float prevTargetPitch = 0;
    bool wasYawMotorOffline = true;
#if defined(HERO) || defined(INFANTRY)
    bool yawZeroed = false;  // the yaw motor and remote have both been online since boot
#endif
#ifdef MCB_HOSTED
    float hostedYawRotorBias = 0;
    bool hostedYawHomed = false;
#endif

public:  // Public Methods
    GimbalSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* yaw, tap::motor::DjiMotor* pitch);

    //~GimbalSubsystem() {}  // Intentionally left blank

    /*
     * Call this function once, outside of the main loop.
     * This function will initalize all of the motors, timers, pidControllers, and any other used
     * object. If you want to know what initializing actually does, ping Teaney in discord, or just
     * Google it. It's pretty cool.
     */
    void initialize();

    /*
     * reads the right joystick values and updates the internal values of where the gimbal needs to
     * go
     */
    void refresh() override;

    /*
     * tells the motors to move the gimbal to its specified angle calculated in update();
     */
    void updateMotors(float changeInTargetYaw, float targetPitch);

    // Last commanded world pitch (positive down), before base-tilt compensation.
    float getPrevTargetPitch();
    void setPrevTargetPitch(float value);

#ifdef MCB_HOSTED
    float getHostedTargetYaw() const { return targetYawAngleWorld; }
#endif

    /*
     * Call this function to set all Turret motors to stop, calculate the voltage level in
     * which to achieve this quickly and packages this information for the motors TO BE SENT over
     * CanBus
     */
    void stopMotors();

    /*
     * Call this function (any number of times) to reZero the yaw motor location. This will be used
     * when first turning on the robot and setting the Turret to where the front of the DriveTrain
     * is. This function should be called when either in the bootup sequence, or when some,
     * undetermined button is pressed on the keyboard.
     */
    void reZeroYaw();

    float getYawEncoderValue();

    float getPitchEncoderValue();

    float getYawVel();
    float getPitchVel();

    float getYawAngleRelativeWorld();

    void clearBuildup();

    bool isYawMotorOnline();

    // Pitch arguments are world pitch and rate (positive down); the head holds them against base tilt.
    void setAngles(float yawAngle, float pitchAngle);
    void setAnglesWithRates(float yaw, float pitch, float yawRate, float pitchRate);
    float getWorldYawRate() const { return yawAngularVelocity; }
    // IMU yaw advanced over the IMU latency the yaw controller assumes (`lat`):
    // the head's world yaw now, not when the IMU sampled it.
    float getCurrentImuYaw() const { return yawAngleRelativeWorld + yawAngularVelocity * lat; }
    float getAimPitch();
    float getAimPitchRate();

private:  // Private Methods
    int getPitchVoltage(float targetAngle, float pitchAngleRelativeGimbal, float pitchAngularVelocity, float dt,
                        std::optional<float> targetRate = std::nullopt);
    float toEncoderPitch(float worldPitch) const;
    float getPitchJointRate();
    int getYawVoltage(float driveTrainAngularVelocity, float yawAngleRelativeWorld, float yawAngularVelocity, float desiredAngleWorld, float inputVel, float dt);

    void resetEncoderIfGainPower();
};
}  // namespace subsystems
