#pragma once

#include "tap/communication/serial/remote.hpp"
#include "tap/control/command.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/gimbal/MouseMoveCommand.hpp"
#include "subsystems/flywheel/FlywheelSubsystem.hpp"
#include "subsystems/flywheel/FlywheelSubsystemConstants.hpp"
#include "subsystems/indexer/IndexerSubsystem.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"
#include "subsystems/ui/objects/Reticle.hpp"

#include "AimPlanner.hpp"
#include "AutoDriveCommand.hpp"

#include "drivers.hpp"

//maybe soon do inheritance, for final assessment this is what AutoAimCommand was previously

namespace commands
{
using subsystems::GimbalSubsystem;
using subsystems::IndexerSubsystem;
using subsystems::JetsonSubsystem;
using subsystems::FlywheelSubsystem;
using tap::communication::serial::Remote;

class AutoAimAndFireCommand : public tap::control::Command
{
public:
    // enum class AutoAimMode : uint8_t {
    //     SENTRY_MODE = 0,
    //     JOYSTICK_ASSIST = 1,
    //     MOUSE_ASSIST = 2
    // };

    AutoAimAndFireCommand(src::Drivers* drivers, GimbalSubsystem* gimbal, IndexerSubsystem* indexer, FlywheelSubsystem* flywheel, JetsonSubsystem* jetson, OdometrySubsystem* odo, AutoDriveCommand* adc, bool isManualControl);

    void initialize() override;

    void execute() override;

    void end(bool interrupted) override;

    bool isFinished() const override;

    const char* getName() const override { return "autoaim command"; }
    
    bool getIsScheduled();
    
    float targetYaw = 0;
    float targetPitch = 0;
    bool targeting = false;
    float deltaX = 0;
    float deltaY = 0;
    float deltaZ = 0;

    CvTarget cvTarget{};  // newest idle look point
    bool receivedCvTargetEver = false;  // any idle point or target state
    bool holdingTargetState = false;
    uint32_t lastFireRequestMs = 0;  // when a plan last scheduled a shot
    bool everRequestedFire = false;

private:
    src::Drivers* drivers;
    GimbalSubsystem* gimbal;
    IndexerSubsystem* indexer;
    FlywheelSubsystem* flywheel;
    JetsonSubsystem* jetson;
    OdometrySubsystem* odo;
    AutoDriveCommand* adc;
    bool isManualControl;

    int numCyclesForBurst = 0;
    static constexpr int CYCLES_UNTIL_BURST = 380; //cycles
    static constexpr float PATROL_SPEED = -0.0002; //rad/cycle
    static constexpr float BURST_AMOUNT = PATROL_SPEED; //rad/cycle, set to PATROL_SPEED to disable burst mode
    static constexpr float PATROL_PITCH = 0.05; // also used for turn to hit

    
    tap::arch::MilliTimeout cvTargetValidTimeout{};
    static constexpr int TARGET_VALID_TIME = 200; //ms, idle CV_TARGET point validity
    // Indexer request to chamber exit; the sentry's 20 ms is timed on the robot (2026-10-28),
    // infantry's is assumed equal.
#if defined(SENTRY) or defined(INFANTRY)
    static constexpr int FIRING_LATENCY_TIME = 20;
#else
    static constexpr int FIRING_LATENCY_TIME = 80;
#endif
#if defined(SENTRY)
    // Chase-mode jump hold, about the yaw loop's settling; see README.md#chase-jump-hold.
    static constexpr float AIM_JUMP_HOLD_M = 0.010f;
    static constexpr float AIM_JUMP_HOLD_S = 0.060f;
#endif
    

    
    // ---- turn-to-hit (sentry) ----
    // When patrolling and we take a hit, latch a world-yaw heading toward the hit source and hold
    // it briefly so CV has a chance to acquire the attacker before normal patrol resumes. This is
    // needed because jetson->getAngleToTurnForSentry() only reports the hit for a single cycle.
    bool turningToHit = false;
    float hitTargetYaw = 0.0f;                           // absolute world yaw (rad) held while facing a hit
    uint32_t hitTurnStartTime = 0;
    static constexpr uint32_t HIT_TURN_DURATION = 500;  // ms to face a hit before resuming patrol

    // ---- target state planning (README "MCBV3 aiming") ----
    static aim::AimTuning makeTuning(float muzzleMps);
    static constexpr float MUZZLE_RETUNE_MPS = 0.1f;  // replan only for a real speed change
    aim::AimControl planner;
#ifdef MCB_AIM_TIMING
    int timingPanel = -1;
#endif
    bool turnToHitPermitted = true;   // flags of the newest frame; defaults match CvTarget's
    bool patrolPermitted = true;

    bool isScheduled = false;
};
}  // namespace commands
