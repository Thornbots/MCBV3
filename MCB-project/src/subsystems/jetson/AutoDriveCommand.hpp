#pragma once

#include <cstdint>
#include <optional>

#include "tap/control/command.hpp"

#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"
#include "subsystems/drivetrain/SawtoothSpin.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/jetson/JetsonSubsystem.hpp"


#include "drivers.hpp"

namespace commands {
using subsystems::DrivetrainSubsystem;
using subsystems::GimbalSubsystem;
using subsystems::JetsonSubsystem;

class AutoDriveCommand : public tap::control::Command {
public:
    // 0 = off; read README.md#nav_goal-timeout before enabling it.
    static constexpr uint32_t NAV_GOAL_TIMEOUT_MS = 0;

    AutoDriveCommand(src::Drivers* drivers, DrivetrainSubsystem* drive, GimbalSubsystem* gimbal,
                     JetsonSubsystem* jetson, OdometrySubsystem* odo, SawtoothSpinConfig spinConfig = {},
                     uint32_t goalTimeoutMs = NAV_GOAL_TIMEOUT_MS)
        : drivers(drivers),
          jetson(jetson),
          drivetrain(drive),
          gimbal(gimbal),
          odo(odo),
          sawtoothSpin(spinConfig),
          goalTimeoutMs(goalTimeoutMs) {
        addSubsystemRequirement(drive);
    }

    void initialize() override;

    void execute() override;

    void end(bool interrupted) override;

    bool isFinished() const override;

    const char* getName() const override { return "auto drive command"; }

    bool getIsScheduled();

private:
    // The 0.84 m spin sweep nearly fills the Starting Zone doorway: spin only once on the goal.
    static constexpr float SPIN_START_RADIUS = 0.025f; // m, inside the 0.05 m doorway waypoint tolerance
    static constexpr float SPIN_STOP_RADIUS = 0.30f;   // m
    static constexpr float SETTLED_SPEED = 0.10f;      // m/s
    static constexpr float SPIN_VELOCITY = 9.0f;       // rad/s
    static constexpr float TRAVEL_HEADING_ERROR = 0.06f; // rad
    static constexpr float SETTLED_YAW_RATE = 0.35f;   // rad/s, before translation or spin starts
    static constexpr float TRAVEL_YAW_RATE = 1.5f;    // rad/s
    static constexpr float WAYPOINT_HANDOFF_RADIUS = 0.25f; // m
    static constexpr float CORNER_LOOKAHEAD = 0.25f;   // m

    src::Drivers* drivers;
    JetsonSubsystem* jetson;
    DrivetrainSubsystem* drivetrain;
    GimbalSubsystem* gimbal;
    OdometrySubsystem* odo;
    SawtoothSpin sawtoothSpin;
    const uint32_t goalTimeoutMs;
    uint32_t lastGoalMs = 0;

    Vector2d targetPosition;
    std::optional<Vector2d> previousGoal;
    std::optional<Vector2d> corner;

    bool isScheduled = false;
    bool hasNavGoal = false;
    bool spinning = false;
    bool travelAligned = false;

};
}  // namespace commands
