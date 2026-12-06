
#include "tap/communication/serial/ref_serial_data.hpp"

#include "OdometrySubsystem.hpp"
#include "OdometrySubsystemConstants.hpp"


namespace subsystems {
    using namespace odo;


void OdometrySubsystem::initialize() {
    drivers->commandScheduler.registerSubsystem(this);
}

float OdometrySubsystem::getStartYaw() {
    return BOOT_YAW;
}




// the pods are x right, y forward of the start: forward is raw y, left is raw -x
void OdometrySubsystem::relocalizeTo(float newX, float newY) {
    if (!std::isfinite(newX) || !std::isfinite(newY)) return;
    updateAimPosition();
    offsetX = newX - aimPosition.getX();
    offsetY = newY - aimPosition.getY();
    navigationLocalized = true;
}


float OdometrySubsystem::getX() {
    return offsetX + getAimX();
}
float OdometrySubsystem::getY() {
    return offsetY + getAimY();
}


// Pods are (right, forward) at boot; rotate (forward, left) into field axes.
void OdometrySubsystem::updateAimPosition() {
    const Vector2d pods(getRawY(), -getRawX());
    aimPosition = aimPosition + (pods - lastPodPosition).rotate(getStartYaw());
    lastPodPosition = pods;
}
float OdometrySubsystem::getAimX() {
    updateAimPosition();
    return aimPosition.getX();
}
float OdometrySubsystem::getAimY() {
    updateAimPosition();
    return aimPosition.getY();
}
}