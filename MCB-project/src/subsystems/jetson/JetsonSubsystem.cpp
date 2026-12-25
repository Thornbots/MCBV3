#include "JetsonSubsystem.hpp"

#include "JetsonSubsystemConstants.hpp"
#include "subsystems/odometry/OdometrySubsystemConstants.hpp"

namespace subsystems {

JetsonSubsystem::JetsonSubsystem(src::Drivers* drivers, GimbalSubsystem* gimbal, OdometrySubsystem* odo) : tap::control::Subsystem(drivers), drivers(drivers), gimbal(gimbal), odo(odo) {
    drivers->uart.setMessageHandler(this, receiveMessage);
}

bool JetsonSubsystem::receiveMessage(void* context, uint16_t type, const uint8_t* bytes, uint16_t length, uint32_t receivedMs) {
    auto& self = *static_cast<JetsonSubsystem*>(context);
    switch (type) {
        case NAV_GOAL: self.navGoalMailbox.store(bytes, length, receivedMs); return true;
        case CV_TARGET: self.cvTargetMailbox.store(bytes, length, receivedMs); return true;
        case RELOCALIZE: self.relocalizeMailbox.store(bytes, length, receivedMs); return true;
        case TARGET_STATE: self.receiveTarget(bytes, length, receivedMs); return true;
#ifndef SENTRY
        case PING: self.pingMailbox.store(bytes, length, receivedMs); return true;
#endif
        default: return false;
    }
}

void JetsonSubsystem::receiveTarget(const uint8_t* bytes, uint16_t length, uint32_t receivedMs) {
    if (length != sizeof(TargetState)) return;
    TargetState in{};
    std::memcpy(&in, bytes, sizeof(in));
    if (in.flags & TARGET_STATE_FLAG_CLEAR) {
        clearMailbox = in;
        clearReceivedMs = receivedMs;
        clearPending = true;
        targetPending = false;
    } else if (in.flags & TARGET_STATE_FLAG_VALID) {
        targetMailbox = in;
        targetReceivedMs = receivedMs;
        targetPending = true;
    }
}

void JetsonSubsystem::initialize() {
    drivers->commandScheduler.registerSubsystem(this);
    // comm.initialize();
}
bool JetsonSubsystem::sendDebug(const uint8_t* data, size_t length) {
    if (length > debugPayload.size() || (length != 0 && data == nullptr) || debugPending)
        return false;
    if (length != 0) std::memcpy(debugPayload.data(), data, length);
    debugLength = length;
    debugPending = true;
    return true;
}

void JetsonSubsystem::serviceDebug() {
    if (!debugPending || !drivers->uart.isWireIdle()) return;
    const uint32_t now = tap::arch::clock::getTimeMilliseconds();
    const int32_t remainingMs = static_cast<int32_t>(nextTelemetryMs - now);
    // Drain DEBUG and the delayed telemetry before a second deadline; 1 ms service each.
    const uint32_t requiredUs = UARTCommunication::wireTimeUs(debugLength + 9U) +
                                UARTCommunication::wireTimeUs(sizeof(Pose) + 9U) + 2000U;
    if (remainingMs <= 0 || requiredUs > (static_cast<uint32_t>(remainingMs) + 10U) * 1000U) return;
    // Charge even a partial/failed write; never retry a partial frame or build backlog.
    drivers->uart.sendMsg(debugPayload.data(), DEBUG, debugLength);
    debugPending = false;
}
#ifdef SENTRY
void JetsonSubsystem::serviceMappingPing() {
    drivers->mapping.tick(tap::arch::clock::getTimeMilliseconds(), [this](uint8_t number) {
        return drivers->uart.isFinishedWriting() && drivers->uart.sendMsg(&number, PING, 1);
    });
}
#endif

void JetsonSubsystem::refresh() {
    const uint32_t now = tap::arch::clock::getTimeMilliseconds();
    // Calibration suspends scheduler refreshes. Resume with fresh samples, not a backlog.
    if (static_cast<uint32_t>(now - lastRefreshMs) > 100U) {
        nextTelemetryMs = now + 10U;
        messageCount = 0;
    }
    lastRefreshMs = now;
    if (odo != nullptr) checkApplyRelocalize();

    drivers->uart.updateSerial();

    hitRing.update();
    
#ifdef SENTRY
    serviceMappingPing();
    if (drivers->mapping.hasPendingPing()) return;
#else
    Ping ping{};
    if (pingMailbox.take(&ping)) sendMsg(&ping);
#endif

    if (relocalizeAckPending) {
        if (now - relocalizeAckMs > 100U) {
            relocalizeAckPending = false;
        } else if (drivers->uart.isWireIdle()) {
            uint8_t ack = 7;
            drivers->uart.sendMsg(&ack, PING, 1);
            relocalizeAckPending = false;  // A partial write must not be retried.
        }
    }

    if (static_cast<int32_t>(now - nextTelemetryMs) >= 0) {
        if (!drivers->uart.isWireIdle()) return;
        messageCount++;
        bool sent = false;

        // 9 poses, 1 ref sys msg
        if (messageCount < 10 && odo != nullptr) {
            Pose p{
                odo->getAimX(),
                odo->getAimY(),
                odo->getXVel(),
                odo->getYVel(),
                gimbal->getAimPitch(),  // aim frame, base tilt included
                std::fmod(gimbal->getCurrentImuYaw() + odo->getStartYaw(), 2 * PI),  // field yaw
#if defined(SENTRY)
                drivers->i2c.odom.isFresh(tap::arch::clock::getTimeMilliseconds(), src::POD_STALE_MS)
                    ? OdomStatus::ODOM_PODS : OdomStatus::ODOM_I2C_DEAD
#else
                OdomStatus::ODOM_PODS
#endif
            };
            sent = sendMsg(&p);
        } else if (messageCount < 10) {
            // No odometry (hero, standard): the chassis stays at (0, 0) so the
            // Jetson still gets gimbal angles and an odom frame to aim in.
            Pose p{
                0.0f,
                0.0f,
                0.0f,
                0.0f,
                gimbal->getAimPitch(),  // world aim pitch, as on the sentry
                std::fmod(gimbal->getCurrentImuYaw() + odo::BOOT_YAW, 2 * PI),
                OdomStatus::ODOM_I2C_DEAD};  // protocol code 2: x/y/vel have no source
            sent = sendMsg(&p);
        } else {  // if(drivers->refSerial.getRefSerialReceivingData()) {

            tap::communication::serial::RefSerial::Rx::GameData gameData = drivers->refSerial.getGameData();
            tap::communication::serial::RefSerial::Rx::RobotData robotData = drivers->refSerial.getRobotData();
            const float chassisWorldYaw = drivers->bmi088.getYaw() - gimbal->getYawEncoderValue();
            const float deltaAngleGotHitIn = drivers->hitTracker.getAngleForRefSys(chassisWorldYaw);
            RefSys r{
                (uint8_t)gameData.gameStage,
                (uint16_t)gameData.stageTimeRemaining,
                (uint16_t)robotData.currentHp,
                static_cast<uint8_t>(static_cast<uint8_t>(robotData.robotId) % 100),  // blue hero is 101, we want to send 1
                deltaAngleGotHitIn,
                // 12.34,
                static_cast<uint8_t>(drivers->refSerial.isBlueTeam(robotData.robotId) << 7 | (robotData.robotBuffStatus.recoveryBuff > 0) << 6 |
                    (robotData.rfidStatus.any(
                        tap::communication::serial::RefSerial::Rx::RFIDActivationStatus::RESUPPLY_ZONE_OUTSIDE_EXCHANGE | tap::communication::serial::RefSerial::Rx::RFIDActivationStatus::RESUPPLY_ZONE_INSIDE_EXCHANGE))
                        << 5 |
                    robotData.rfidStatus.any(tap::communication::serial::RefSerial::Rx::RFIDActivationStatus::CENTRAL_BUFF) << 4 |
                    gameData.eventData.siteData.any(tap::communication::serial::RefSerial::Rx::SiteData::CENTRAL_BUFF_OCCUPIED_TEAM) << 3 |
                    gameData.eventData.siteData.any(tap::communication::serial::RefSerial::Rx::SiteData::CENTRAL_BUFF_OCCUPIED_OPPONENT) << 2 |
                    robotData.robotPower.any(tap::communication::serial::RefSerial::Rx::RobotPower::CHASSIS_HAS_POWER) << 1 |
                    robotData.robotPower.any(tap::communication::serial::RefSerial::Rx::RobotPower::GIMBAL_HAS_POWER))};
            // needToSendRefData = !
            sent = sendMsg(&r);
            if (sent) drivers->hitTracker.consumeReportedHit();
        }
        if (!sent) { --messageCount; return; }
        if (messageCount == 10) messageCount = 0;
        nextTelemetryMs += 10U; // Retain overdue slots; never skip a deadline.
    }
    serviceDebug();
}

void JetsonSubsystem::checkApplyRelocalize() {
    Relocalize relocalize_msg;
    if (relocalizeMailbox.take(&relocalize_msg) && odo->relocalizeTo(relocalize_msg.x, relocalize_msg.y)) {
        relocalizeAckPending = true;
        relocalizeAckMs = tap::arch::clock::getTimeMilliseconds();
    }
}

// TODO: ros-driven navigation is going likely going to change a lot
bool JetsonSubsystem::updateROS(Vector2d* targetPosition, Vector2d* targetVelocity, Vector2d*) {
    NavGoal navGoal;
    if (!navGoalMailbox.takeFresh(&navGoal, tap::arch::clock::getTimeMilliseconds(), NAV_GOAL_MAX_AGE_MS)) return false;
    if (odo == nullptr || !odo->isNavigationLocalized()) return false;
    *targetPosition = Vector2d(navGoal.x, navGoal.y);
    *targetVelocity = Vector2d(0, 0);

    return true;
}

// Updates the contents of cvTarget and returns true if there was a new message, false if there wasn't a new message.
bool JetsonSubsystem::getCvTarget(CvTarget* cvTarget) {
    return cvTargetMailbox.takeFresh(cvTarget, tap::arch::clock::getTimeMilliseconds(), CV_TARGET_MAX_AGE_MS);
}
bool JetsonSubsystem::getTargetState(TargetState* targetState, uint32_t* receivedMs) {
    if (!clearPending && !targetPending) return false;
    const bool clear = clearPending;
    *targetState = clear ? clearMailbox : targetMailbox;
    if (receivedMs != nullptr) *receivedMs = clear ? clearReceivedMs : targetReceivedMs;
    if (clear) clearPending = false;
    else targetPending = false;
    return true;
}
};  // namespace subsystems
