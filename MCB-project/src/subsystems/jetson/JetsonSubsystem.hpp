#pragma once
#include <array>
#include <cstddef>

#include "tap/algorithms/ballistics.hpp"
#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/periodic_timer.hpp"
#include "tap/board/board.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/motor/servo.hpp"
#include "util/Pose2d.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/odometry/OdometrySubsystem.hpp"
#include "subsystems/ui/objects/HitRing.hpp"

#include "drivers.hpp"

using namespace communication;
using namespace tap::algorithms::ballistics;

namespace subsystems {

// Named after the Jetson's ROS topic each one carries. Wire layouts:
// ros2_dji_serial_bridge's UART_PROTOCOL.md, the Jetson's side of this file.
enum UartMessage : uint8_t{
    // incoming
    NAV_GOAL = 0,
    CV_TARGET = 1,
    RELOCALIZE = 4,
    TARGET_STATE = 7,

    // outgoing
    POSE = 2,
    REF_SYS = 3,
    DEBUG = 6,
    
    // bidirectional
    PING = 5,

};


enum OdomStatus : uint8_t{
    ODOM_PODS = 0,                  // odometry pods healthy, best accuracy
    ODOM_DRIVETRAIN = 1,            // drivetrain odometry, degraded by wheel slip
    ODOM_I2C_DEAD = 2,              // I2C bus dead, no pod data, no fallback
    ODOM_I2C_DEAD_DRIVETRAIN = 3    // I2C bus dead, drivetrain odometry instead
};

// Navigation fixes use the field frame; raw POSE starts at (0, 0).
// Field x points toward blue's base (OdometrySubsystemConstants.hpp).

// =================== Incoming message types =======================

// where sentry wants to go
struct NavGoal
{
    float x = 0; //meters
    float y = 0; //meters
};


static constexpr uint8_t CV_TARGET_FLAG_TYPE_C_BASED_PATROL = 0x02; // 0 stops patrolling, 1 allows it
static constexpr uint8_t CV_TARGET_FLAG_TURN_TO_HIT = 0x04;         // 0 stops turning toward a hit, 1 allows it
static constexpr uint8_t CV_TARGET_FLAGS_DEFAULT = CV_TARGET_FLAG_TURN_TO_HIT | CV_TARGET_FLAG_TYPE_C_BASED_PATROL;
// Idle look point: x/y/z in the Jetson's raw aim odom (REP-105, z up). Never a target or a fire request.
struct CvTarget
{
    float x = 0;           // meters
    float y = 0;           // meters
    float z = 0;           // meters, up
    uint8_t flags = CV_TARGET_FLAGS_DEFAULT;     // CV_TARGET_FLAG_* bits; 0 and 3-7 reserved (0)
} modm_packed;
static_assert(sizeof(CvTarget) == 13, "CV_TARGET payload is 13 bytes");

static constexpr uint8_t TARGET_STATE_FLAG_VALID = 0x01;               // assigned model
static constexpr uint8_t TARGET_STATE_FLAG_TYPE_C_BASED_PATROL = 0x02; // as CV_TARGET's bit 1
static constexpr uint8_t TARGET_STATE_FLAG_CLEAR = 0x04;               // release; overrides valid
// Tracked enemy armor model in raw aim odom at the state's stamp. Ages are the
// bridge's at write time; the MCB adds time since receipt.
struct TargetState
{
    float center[3];        // m
    float velocity[3];      // m/s
    float acceleration[3];  // m/s^2
    float yaw;              // rad, [-pi, pi)
    float yaw_rate;         // rad/s, + CCW
    float radius[2];        // m
    float z_offset[2];      // m
    float panel[3];         // m
    uint16_t state_age_ms;      // write time - header.stamp
    uint16_t detection_age_ms;  // write time - detection_stamp
    uint16_t track_id;
    uint8_t confidence;     // round(confidence * 255)
    uint8_t flags;          // TARGET_STATE_FLAG_*; 3-7 reserved (0)
} modm_packed;
static_assert(sizeof(TargetState) == 80, "TARGET_STATE payload is 80 bytes");
static_assert(offsetof(TargetState, yaw) == 36 && offsetof(TargetState, radius) == 44 &&
              offsetof(TargetState, z_offset) == 52 && offsetof(TargetState, panel) == 60 &&
              offsetof(TargetState, state_age_ms) == 72 && offsetof(TargetState, track_id) == 76 &&
              offsetof(TargetState, flags) == 79, "TARGET_STATE offsets");
// The bridge stamps ages as it starts writing; the frame (7-byte DJI header,
// payload, CRC16) completes one airtime later, when the MCB stamps receipt.
static constexpr float TARGET_STATE_AIRTIME_S = UARTCommunication::wireTimeUs(7 + sizeof(TargetState) + 2) * 1e-6f;

//where lidar thinks the robot is
struct Relocalize
{
    float x = 0; //meters
    float y = 0; //meters
} modm_packed;


// =================== Output message types =======================

struct Pose
{
    float x;          //meters
    float y;          //meters
    float vel_x;      //meters/second
    float vel_y;      //meters/second
    float head_pitch; //rad
    float head_yaw;   //rad, field frame, counterclockwise, fmod range (-2pi, 2pi)
    OdomStatus odom_status;
} modm_packed;

struct RefSys
{
    uint8_t game_stage;
    uint16_t stage_time_remaining;
    uint16_t robot_hp;
    uint8_t robot_id; //if was on red team, so hero will always be 1 and not 101
    float delta_angle_got_hit_in; // current chassis-relative bearing, radians, CCW positive; 123 means none since last REF_SYS

    uint8_t booleans;
    // bool isOnBlueTeam;
    // bool isHealing;
    // bool isInReloadZone;
    // bool isInCenterZone;
    // bool doesTeamOccupyCenterZone;
    // bool doesOpponentTeamOccupyCenterZone;
    // bool doesChassisHavePower;
    // bool doesGimbalHavePower;
} modm_packed;

struct Ping
{
    uint8_t number=0;
} modm_packed;

// ==== struct type to enum mapping ===
template<typename T>
struct StructToMessageType;
template<> struct StructToMessageType<NavGoal> { static constexpr UartMessage value = NAV_GOAL; };
template<> struct StructToMessageType<CvTarget> { static constexpr UartMessage value = CV_TARGET; };
template<> struct StructToMessageType<TargetState> { static constexpr UartMessage value = TARGET_STATE; };
template<> struct StructToMessageType<Pose> { static constexpr UartMessage value = POSE; };
template<> struct StructToMessageType<RefSys> { static constexpr UartMessage value = REF_SYS; };
template<> struct StructToMessageType<Relocalize> { static constexpr UartMessage value = RELOCALIZE; };
template<> struct StructToMessageType<Ping> { static constexpr UartMessage value = PING; };


class JetsonSubsystem : public tap::control::Subsystem {
private:  // Private Variables
    src::Drivers* drivers;
    GimbalSubsystem* gimbal;
    OdometrySubsystem* odo;
    HitRing hitRing{drivers, gimbal};

    uint32_t nextTelemetryMs = tap::arch::clock::getTimeMilliseconds() + 10U;
    uint32_t lastRefreshMs = tap::arch::clock::getTimeMilliseconds();
    uint8_t messageCount = 0;
    std::array<uint8_t, 128> debugPayload{};
    size_t debugLength = 0;
    bool debugPending = false;
    bool relocalizeAckPending = false;
    uint32_t relocalizeAckMs = 0;
    TargetState targetMailbox{}, clearMailbox{};
    uint32_t targetReceivedMs = 0, clearReceivedMs = 0;
    bool targetPending = false, clearPending = false;

    // Latest unconsumed payload of one message type: a newer frame of the same type
    // replaces it, other types never do. Wrong-size frames are dropped.
    template<class T>
    struct Mailbox {
        T value{};
        uint32_t receivedMs = 0;
        bool pending = false;
        void store(const uint8_t* bytes, uint16_t length, uint32_t nowMs) {
            if (length != sizeof(T)) return;
            std::memcpy(&value, bytes, sizeof(T));
            receivedMs = nowMs;
            pending = true;
        }
        bool take(T* output) {
            if (!pending) return false;
            pending = false;
            *output = value;
            return true;
        }
        // Also consumes a payload that is too old, without delivering it.
        bool takeFresh(T* output, uint32_t nowMs, uint32_t maxAgeMs) {
            if (pending && static_cast<uint32_t>(nowMs - receivedMs) > maxAgeMs) pending = false;
            return take(output);
        }
    };
    // Nothing overwrites an idle command's mailbox once its stream stops, so a command
    // scheduled later must not act on what is left there.
    static constexpr uint32_t NAV_GOAL_MAX_AGE_MS = 500;   // waypoint_nav repeats at 10 Hz
    static constexpr uint32_t CV_TARGET_MAX_AGE_MS = 200;  // the idle point's validity
    Mailbox<NavGoal> navGoalMailbox;
    Mailbox<CvTarget> cvTargetMailbox;
    Mailbox<Relocalize> relocalizeMailbox;
#ifndef SENTRY
    Mailbox<Ping> pingMailbox;
#endif
    static bool receiveMessage(void* context, uint16_t type, const uint8_t* bytes, uint16_t length, uint32_t receivedMs);
    void receiveTarget(const uint8_t* bytes, uint16_t length, uint32_t receivedMs);


public:  // Public Methods
    JetsonSubsystem(src::Drivers* drivers, GimbalSubsystem* gimbal, OdometrySubsystem* odo);

    ~JetsonSubsystem() {}

    void initialize();

    void refresh() override;

    // Cooperative main-loop API, not ISR/thread safe. Copies one value; false drops it.
    // Accepts nullptr only for length zero. No allocation or UART I/O here.
    bool sendDebug(const uint8_t* data, size_t length);

#ifdef SENTRY
    // Also serviced while IMU calibration prevents scheduler refreshes.
    void serviceMappingPing();
#endif
    
    // Apply a navigation fix without changing raw POSE or gimbal aim odometry.
    void checkApplyRelocalize();

    bool updateROS(Vector2d* targetPosition, Vector2d* targetVelocity, Vector2d* jetsonExpectedPosition);

    // AutoAimAndFireCommand knows how to interpret the CvTarget message
    bool getCvTarget(CvTarget* cvTarget);
    // Same for TARGET_STATE; also reports when the frame arrived (ms), so the caller
    // can age it: wire age + time since receipt.
    bool getTargetState(TargetState* targetState, uint32_t* receivedMs);
    


private:  // Private Methods
    void serviceDebug();

    template<class msg_type> 
    inline bool sendMsg(msg_type* msg){
        bool status = drivers->uart.isFinishedWriting(); //TODO: this is not necessary because uart has a buffer?
        if(status)
            return drivers->uart.sendMsg((uint8_t*)msg, StructToMessageType<msg_type>::value, sizeof(msg_type));
        return false;
    }
    
    
};
}  // namespace subsystems
