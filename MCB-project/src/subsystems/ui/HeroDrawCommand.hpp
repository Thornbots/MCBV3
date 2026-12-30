#pragma once

#include "tap/control/command.hpp"

#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"
#include "subsystems/flywheel/FlywheelSubsystem.hpp"
#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/indexer/HeroIndexerSubsystem.hpp"
#include "subsystems/ui/UISubsystem.hpp"

#include "util/ui/GraphicsContainer.hpp"
#include "objects/ChassisOrientationIndicator.hpp"
#include "objects/LaneAssistLines.hpp"
#include "objects/Reticle.hpp"
#include "objects/SupercapChargeIndicator.hpp"
#include "objects/HitRing.hpp"
#include "objects/PredictedRemainingShotsIndicator.hpp"
#include "objects/AllRobotHealthNumbers.hpp"
#include "objects/Countdown.hpp"
#include "objects/LinearVelocityIndicator.hpp"
#include "objects/ImuRecalibrationIndicator.hpp"
#include "drivers.hpp"

namespace commands {
using subsystems::UISubsystem;

class HeroDrawCommand : public tap::control::Command, GraphicsContainer {
public:
    HeroDrawCommand(src::Drivers* drivers, UISubsystem* ui, GimbalSubsystem* gimbal, FlywheelSubsystem* flywheel, HeroIndexerSubsystem* indexer, DrivetrainSubsystem* drivetrain)
        : drivers(drivers),
          ui(ui),
          gimbal(gimbal),
          flywheel(flywheel),
          indexer(indexer),
          drivetrain(drivetrain) {
        addSubsystemRequirement(ui);

        addGraphicsObject(&lane);
        addGraphicsObject(&supercap);
        addGraphicsObject(&orient);
        addGraphicsObject(&reticle);
        addGraphicsObject(&ring);
        addGraphicsObject(&remain);
        addGraphicsObject(&numbers);
        addGraphicsObject(&countdown);
        addGraphicsObject(&velo);
        addGraphicsObject(&recal);
    };

    void initialize() override { ui->setTopLevelContainer(this); };

    void execute() override {
        lane.update();
        supercap.update();
        orient.update();
        reticle.update();
        ring.update();
        remain.update();
        numbers.update();
        countdown.update();
        velo.update();
        recal.update();
    };

    void end(bool) override { };

    bool isFinished() const override { return false; };

    const char* getName() const override { return "hero ui draw command"; }

private:
    src::Drivers* drivers;
    UISubsystem* ui;
    GimbalSubsystem* gimbal;
    FlywheelSubsystem* flywheel;
    HeroIndexerSubsystem* indexer;
    DrivetrainSubsystem* drivetrain;

    // Add each object here and in the constructor, or it is never drawn.
    LaneAssistLines lane{gimbal};
    SupercapChargeIndicator supercap{drivetrain};
    ChassisOrientationIndicator orient{true, drivers, gimbal, drivetrain};
    Reticle reticle{drivers, gimbal, indexer};
    HitRing ring{drivers, gimbal};
    PredictedRemainingShotsIndicator remain{drivers, indexer};
    AllRobotHealthNumbers numbers{drivers};
    Countdown countdown{drivers};
    LinearVelocityIndicator velo{drivetrain};
    ImuRecalibrationIndicator recal{drivers};
};
}  // namespace commands