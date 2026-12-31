#include "GimbalSubsystem.hpp"

#include <cmath>

#include "tap/communication/serial/ref_serial_data.hpp"

#include "GimbalSubsystemConstants.hpp"

int voltage;
float velocity;
namespace subsystems {
using namespace tap::communication::serial;
float encoderOffset = YAW_OFFSET;
#ifdef MCB_HOSTED
static constexpr float hostedYawHome = YAW_OFFSET;
#endif
GimbalSubsystem::GimbalSubsystem(src::Drivers* drivers, tap::motor::DjiMotor* yaw, tap::motor::DjiMotor* pitch) : tap::control::Subsystem(drivers), drivers(drivers), motorYaw(yaw), motorPitch(pitch) {
    distYaw = std::uniform_int_distribution<>(-YAW_DIST_RANGE, YAW_DIST_RANGE);
    distPitch = std::uniform_int_distribution<>(-PITCH_DIST_RANGE, PITCH_DIST_RANGE);
}

void GimbalSubsystem::initialize() {
    motorPitch->initialize();
    motorYaw->initialize();

    targetYawAngleWorld += yawAngleRelativeWorld;
    drivers->commandScheduler.registerSubsystem(this);

    drivers->hitTracker.setGetYawEncoderFunction([this] { return this->getYawEncoderValue(); });
}
void GimbalSubsystem::refresh() {
#ifdef MCB_HOSTED
    // Taproot's first rotor angle is never negative, so choose the rotor turn nearest home.
    if (!hostedYawHomed && isYawMotorOnline() && tap::arch::clock::getTimeMilliseconds() > 0) {
        const float rotor = motorYaw->getEncoder()->getPosition().getUnwrappedValue();
        hostedYawRotorBias = rotor - std::remainder(rotor, 2 * PI);
        hostedYawHomed = true;
    }
#endif
    if (isYawMotorOnline() && wasYawMotorOffline) {
        targetYawAngleWorld = yawAngleRelativeWorld;
#if defined(SENTRY)
        // The absolute sensor already saw any turn made while the rotor went unread.
        resetYawEncoder();
#endif
    }

    yawAngularVelocity = drivers->bmi088.getGz();

#if defined(INFANTRY) or defined(HERO)
    gimbalPitchAngularVelocity = drivers->bmi088.getGx();

    // The BMI088 x axis lies along the pitch axis.
    gimbalPitchAngleRelativeWorld = drivers->bmi088.getRoll();
    holdTilt = gimbalPitchAngleRelativeWorld;
    holdTiltRate = gimbalPitchAngularVelocity;

#elif defined(SENTRY)
    baseTilt.update(drivers->bmi088.getGx(), drivers->bmi088.getGy(), drivers->bmi088.getGz(), dt);
    gimbalPitchAngleRelativeWorld = baseTilt.angle;
    gimbalPitchAngularVelocity = baseTilt.rate;
    holdTilt = baseTilt.holdAngle;
    holdTiltRate = baseTilt.holdRate;
#endif

    driveTrainAngularVelocity = yawAngularVelocity - getYawVel();
    yawAngleRelativeWorld = drivers->bmi088.getYaw();

    // A motor can obey a command before its first feedback arrives, so an offline one gets zero too.
    if (!isYawMotorOnline() || wasYawMotorOffline) {
        absoluteYawRate.reset();
        yawController.clearBuildup(YAW_RECONNECT_KEEPS_SPEED ? yawAngularVelocity : 0);
        yawMotorVoltage = 0;
    }
    wasYawMotorOffline = !isYawMotorOnline();

    motorPitch->setDesiredOutput(pitchMotorVoltage);
    motorYaw->setDesiredOutput(yawMotorVoltage);
}

void GimbalSubsystem::setAngles(float yawAngle, float pitchAngle) {
    const float change = std::remainder(yawAngle - targetYawAngleWorld, 2 * PI);
    applyYawSetpoint(change, pitchAngle, absoluteYawRate.update(yawAngle, dt));
}

void GimbalSubsystem::setAnglesWithRates(float yaw, float pitch, float yawRate, float pitchRate) {
    absoluteYawRate.reset();
    resetEncoderIfGainPower();
    targetYawAngleWorld += std::remainder(yaw-targetYawAngleWorld, 2*PI);
    prevTargetPitch = std::clamp(pitch, -MAX_PITCH_DOWN, MAX_PITCH_UP);
    const float target = toEncoderPitch(pitch);
    float rate = pitchRate - (PITCH_HOLDS_WORLD ? holdTiltRate : 0.0f);
    // Feed-forward into a joint limit only drives the head against its stop.
    if ((target >= MAX_PITCH_UP && rate > 0) || (target <= -MAX_PITCH_DOWN && rate < 0)) rate = 0;
    pitchMotorVoltage = getPitchVoltage(target, getPitchEncoderValue(), getPitchJointRate(), dt, rate);
    yawMotorVoltage = getYawVoltage(driveTrainAngularVelocity, yawAngleRelativeWorld,
        yawAngularVelocity, targetYawAngleWorld, yawRate, dt);
}

float GimbalSubsystem::toEncoderPitch(float worldPitch) const {
    const float tilt = PITCH_HOLDS_WORLD ? holdTilt : 0.0f;
    return std::clamp(worldPitch - tilt, -MAX_PITCH_DOWN, MAX_PITCH_UP);
}

float GimbalSubsystem::getPitchJointRate() { return motorPitch->getEncoder()->getVelocity() / PITCH_RATIO; }

float GimbalSubsystem::getAimPitch() { return getPitchEncoderValue() + gimbalPitchAngleRelativeWorld; }

float GimbalSubsystem::getAimPitchRate() { return getPitchJointRate() + gimbalPitchAngularVelocity; }

void GimbalSubsystem::setPrevTargetPitch(float value) { prevTargetPitch = value; }

void GimbalSubsystem::updateMotors(float changeInTargetYaw, float targetPitch) {
    absoluteYawRate.reset();
    applyYawSetpoint(changeInTargetYaw, targetPitch, changeInTargetYaw / dt);
}

void GimbalSubsystem::applyYawSetpoint(float changeInTargetYaw, float targetPitch, float targetYawRate) {
    resetEncoderIfGainPower();
    prevTargetPitch = std::clamp(targetPitch, -MAX_PITCH_DOWN, MAX_PITCH_UP);
    driveTrainEncoder = getYawEncoderValue();
    yawEncoderCache = driveTrainEncoder;
    targetYawAngleWorld += changeInTargetYaw;
    pitchMotorVoltage = getPitchVoltage(toEncoderPitch(targetPitch), getPitchEncoderValue(), getPitchJointRate(), dt);
    yawMotorVoltage = getYawVoltage(driveTrainAngularVelocity, yawAngleRelativeWorld, yawAngularVelocity, targetYawAngleWorld, targetYawRate, dt);
}

float GimbalSubsystem::getPrevTargetPitch() { return prevTargetPitch; }

void GimbalSubsystem::resetEncoderIfGainPower() {
    const bool ready = motorYaw->isMotorOnline() && drivers->remote.isConnected();
#if defined(HERO) || defined(INFANTRY)
    // Nothing can measure the head angle again: zeroing after the first ready would lose it.
    if (yawZeroed) return;
    yawZeroed = ready;
#else
    if (ready) return;
#endif
    resetYawEncoder();
}

void GimbalSubsystem::resetYawEncoder() {
#if defined(SENTRY)
    encoderOffset = drivers->adc1_pa6_read() * (-2 * PI / 4096) + YAW_OFFSET;
#endif
    motorYaw->getEncoder()->resetEncoderValue();
#ifdef MCB_HOSTED
    hostedYawRotorBias = 0;
#endif
}

void GimbalSubsystem::stopMotors() {
    pitchMotorVoltage = 0;
    yawMotorVoltage = 0;

    resetEncoderIfGainPower();
    targetYawAngleWorld = yawAngleRelativeWorld;

    clearBuildup();
}

void GimbalSubsystem::clearBuildup() {
    absoluteYawRate.reset();
    pitchController.clearBuildup();
    yawController.clearBuildup();
    yawController.estimateYawPos(yawAngleRelativeWorld, yawAngularVelocity, driveTrainAngularVelocity);
}

void GimbalSubsystem::reZeroYaw() {
    absoluteYawRate.reset();
    yawAngleRelativeWorld = 0.0;
    targetYawAngleWorld = 0.0;
}

int GimbalSubsystem::getYawVoltage(
    [[maybe_unused]] float driveTrainAngularVelocity,
    [[maybe_unused]] float yawAngleRelativeWorld,
    [[maybe_unused]] float yawAngularVelocity,
    [[maybe_unused]] float desiredAngleWorld,
    [[maybe_unused]] float inputVel,
    [[maybe_unused]] float dt) {
#if defined(yaw_sysid)
    voltage = distYaw(gen);
    velocity = yawAngularVelocity;
    return voltage;
#elif defined(drivetrain_sysid)
    return 0;
#else
    return 1000 * yawController.calculate(yawAngleRelativeWorld, yawAngularVelocity, driveTrainAngularVelocity, desiredAngleWorld, inputVel, dt);
#endif
}

// Encoder frame, rad and rad/s; targetRate defaults to the target's own change.
int GimbalSubsystem::getPitchVoltage([[maybe_unused]] float targetAngle, [[maybe_unused]] float pitchAngleRelativeGimbal, [[maybe_unused]] float pitchAngularVelocity, [[maybe_unused]] float dt, [[maybe_unused]] std::optional<float> targetRate) {
#if defined(pitch_sysid)
    return distPitch(gen);
#elif defined(drivetrain_sysid)
    return 0;
#else
    if (targetRate) return 1000 * pitchController.calculateWithRate(pitchAngleRelativeGimbal, pitchAngularVelocity, targetAngle, *targetRate, dt);
    return 1000 * pitchController.calculate(pitchAngleRelativeGimbal, pitchAngularVelocity, targetAngle, dt);
#endif
}

float GimbalSubsystem::getYawEncoderValue() {
#ifdef MCB_HOSTED
    const float rotor = motorYaw->getEncoder()->getPosition().getUnwrappedValue() - hostedYawRotorBias;
    return std::fmod(rotor / YAW_TOTAL_RATIO + encoderOffset - hostedYawHome, 2 * PI);
#else
    return std::fmod(motorYaw->getEncoder()->getPosition().getUnwrappedValue() / YAW_TOTAL_RATIO + encoderOffset, 2 * PI);
#endif
}

float GimbalSubsystem::getPitchEncoderValue() {
    float raw = (motorPitch->getEncoder()->getPosition().getUnwrappedValue());
    // The boot reading is single-turn, so pitch is known modulo 2*PI/PITCH_RATIO: take the
    // angle nearest zero.
    pitchAngle = std::remainder(raw / PITCH_RATIO - PITCH_OFFSET, 2 * PI / PITCH_RATIO);
    SetPitchOffsettoEXACTLYthisNumberWhenTheHeadisHeldFlat = raw/PITCH_RATIO;
    return pitchAngle;
}
float GimbalSubsystem::getYawVel() { return motorYaw->getEncoder()->getVelocity() / YAW_TOTAL_RATIO; }
float GimbalSubsystem::getPitchVel() { return motorPitch->getEncoder()->getVelocity(); }
float GimbalSubsystem::getYawAngleRelativeWorld() { return yawController.estimatedPosition; }

bool GimbalSubsystem::isYawMotorOnline() { return motorYaw->isMotorOnline(); }
}  // namespace subsystems
