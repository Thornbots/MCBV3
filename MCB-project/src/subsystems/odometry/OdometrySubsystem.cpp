
#include "OdometrySubsystem.hpp"

#include "drivers.hpp"
#include "OdometrySubsystem.hpp"
#include "OdometryUnit.hpp"

namespace subsystems {
using namespace odo;


OdometrySubsystem::OdometrySubsystem(src::Drivers* drivers, OdometryUnit* odoUnit, GimbalSubsystem* gimbal): tap::control::Subsystem(drivers), drivers(drivers), odoUnit(odoUnit), gimbal(gimbal){
}


void OdometrySubsystem::initialize() {
    drivers->commandScheduler.registerSubsystem(this);
}


void OdometrySubsystem::refresh() {
    updateAimPosition();
    odoUnit->refresh();
}


float OdometrySubsystem::getStartYaw() {
    return BOOT_YAW;
}






// the pods are x right, y forward of the start: forward is raw y, left is raw -x
bool OdometrySubsystem::relocalizeTo(float newX, float newY) {
    if (!std::isfinite(newX) || !std::isfinite(newY)) return false;
    if (!updateAimPosition()) return false;
    offsetX = newX - aimPosition.getX();
    offsetY = newY - aimPosition.getY();
    navigationLocalized = true;
    return true;
}


float OdometrySubsystem::getX() {
    return offsetX + getAimX();
}
float OdometrySubsystem::getY() {
    return offsetY + getAimY();
}


// Pods are (right, forward) at boot; rotate (forward, left) into field axes.
bool OdometrySubsystem::updateAimPosition() {
    const float rawX = odoUnit->getRawX();
    const float rawY = odoUnit->getRawY();
    if (!std::isfinite(rawX) || !std::isfinite(rawY)) {
        navigationLocalized = false;
        return false;
    }
    const Vector2d pods(rawY, -rawX);
    aimPosition = aimPosition + (pods - lastPodPosition).rotate(getStartYaw());
    lastPodPosition = pods;
    return true;
}
float OdometrySubsystem::getAimX() {
    updateAimPosition();
    return aimPosition.getX();
}
float OdometrySubsystem::getAimY() {
    updateAimPosition();
    return aimPosition.getY();
}





void OdometrySubsystem::pointForwards() {
    odoAngleRelativeWorld = gimbal->getYawAngleRelativeWorld() - gimbal->getYawEncoderValue() + odoUnit->getOdoEncoderValue();
    odoVelRelativeWorld = drivers->bmi088.getGz() - gimbal->getYawVel() + odoUnit->getOdoVel();
    float dtAngularVelo = drivers->bmi088.getGz() - gimbal->getYawVel();
    odoUnit->updateMotor(-dtAngularVelo/200, odoAngleRelativeWorld, odoVelRelativeWorld, dtAngularVelo);
}



// Same axes change as updateAimPosition().
float OdometrySubsystem::getXVel(){
    return Vector2d(odoUnit->getYVel(), -odoUnit->getXVel()).rotate(getStartYaw()).getX();
}
float OdometrySubsystem::getYVel(){
    return Vector2d(odoUnit->getYVel(), -odoUnit->getXVel()).rotate(getStartYaw()).getY();
}


}