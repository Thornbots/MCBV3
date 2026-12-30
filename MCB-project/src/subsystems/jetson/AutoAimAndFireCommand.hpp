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

    CvTarget cvTarget{};
    bool receivedCvTargetEver = false;
    bool holdingTargetState = false;
    uint32_t lastFireRequestMs = 0;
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
    static constexpr int CYCLES_UNTIL_BURST = 380;
    static constexpr float PATROL_SPEED = -0.0002; // rad/cycle
    static constexpr float BURST_AMOUNT = PATROL_SPEED; // rad/cycle; PATROL_SPEED disables bursts
    static constexpr float PATROL_PITCH = 0.05; // rad

    
    tap::arch::MilliTimeout cvTargetValidTimeout{};
    static constexpr int TARGET_VALID_TIME = 200; // ms
    // ms from indexer request to chamber exit. Sentry's is measured; infantry's assumes the same.
#if defined(SENTRY) or defined(INFANTRY)
    static constexpr int FIRING_LATENCY_TIME = 20;
#else
    static constexpr int FIRING_LATENCY_TIME = 80;
#endif
#if defined(SENTRY)
    static constexpr float AIM_JUMP_HOLD_M = 0.010f;
    static constexpr float AIM_JUMP_HOLD_S = 0.060f;
#endif
    

    
    // didHitThisControlCycle() lasts one cycle: latch the heading so CV has time to acquire.
    bool turningToHit = false;
    float hitTargetYaw = 0.0f;                           // rad, world yaw
    uint32_t hitTurnStartTime = 0;
    static constexpr uint32_t HIT_TURN_DURATION = 500;  // ms

    static aim::AimTuning makeTuning(float muzzleMps);
    static constexpr float MUZZLE_RETUNE_MPS = 0.1f;
    aim::AimControl planner;
#ifdef MCB_AIM_TIMING
    int timingPanel = -1;
#endif
    bool turnToHitPermitted = true;   // defaults match CvTarget's flags
    bool patrolPermitted = true;

    bool isScheduled = false;
};
}  // namespace commands
