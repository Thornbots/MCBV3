#pragma once
#include "robots/RobotControl.hpp"
#include "robots/infantry/InfantryHardware.hpp"
#include "subsystems/drivetrain/DrivetrainDriveCommand.hpp"
#include "subsystems/drivetrain/DrivetrainStopCommand.hpp"
#include "subsystems/flywheel/ShooterStartCommand.hpp"
#include "subsystems/flywheel/ShooterStopCommand.hpp"
#include "subsystems/gimbal/GimbalStopCommand.hpp"
#include "subsystems/gimbal/JoystickMoveCommand.hpp"
#include "subsystems/gimbal/MouseMoveCommand.hpp"
#include "subsystems/indexer/IndexerIdleCommand.hpp"
#include "subsystems/indexer/IndexerNBallsCommand.hpp"
#include "subsystems/indexer/IndexerStopCommand.hpp"
#include "subsystems/indexer/IndexerUnjamCommand.hpp"
#include "subsystems/indexer/SingleIndexerSubsystem.hpp"
#include "subsystems/jetson/AutoAimAndFireCommand.hpp"
#include "subsystems/servo/CloseServoCommand.hpp"
#include "subsystems/servo/OpenServoCommand.hpp"
#include "subsystems/servo/ServoSubsystem.hpp"
#include "subsystems/ui/InfantryDrawCommand.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "subsystems/odometry/DrivetrainOdometry.hpp"
#include "subsystems/odometry/OdometrySubsystem.hpp"
#include "util/trigger.hpp"

#include "drivers.hpp"

namespace robots {
class InfantryControl : public ControlInterface {
public:
    InfantryControl(src::Drivers* drivers) : drivers(drivers), hardware(InfantryHardware{drivers}) {}
    void initialize() override {
        gimbal.initialize();
        flywheel.initialize();
        indexer.initialize();
        drivetrain.initialize();
        ui.initialize();
        servo.initialize();
        jetson.initialize();
        odo.initialize();

        drivers->commandScheduler.addCommand(&closeServo);

        gimbal.setDefaultCommand(&stopGimbal);
        flywheel.setDefaultCommand(&shooterStop);
        drivetrain.setDefaultCommand(&stopDriveCommand);
        indexer.setDefaultCommand(&indexerIdle);

        controllerShootTrigger.onTrue(&indexerSingle)->onTrue(&shooterStart)->onTrue(&closeServo);
        controllerUnjamTrigger.whileTrue(&indexerUnjam)->onTrue(&openServo);

        stopFlywheelTrigger.onTrue(&shooterStop);

        keyboardUnjamTrigger.whileTrue(&indexerUnjam)->onTrue(&openServo);
        mouseShootSingleTrigger.onTrue(&indexerSingle)->onTrue(&shooterStart)->onTrue(&closeServo);
        mouseShootFastTrigger.whileTrue(&indexer20Hz)->onTrue(&shooterStart)->onTrue(&closeServo);
        mouseAimTrigger.onTrue(&shooterStart)->onTrue(&closeServo);

        keyboardUITrigger.onTrue(&draw)->onTrue(&drivetrainFollowKeyboard)->onTrue(&lookMouse);
        drivers->commandScheduler.addCommand(&draw);

        keyboardPeekLeftTrigger.onTrue(&peekLeft);
        keyboardPeekRightTrigger.onTrue(&peekRight);
        keyboardPeekNoneTrigger.onTrue(&beybladeKeyboard);

        keyboardStopBeybladeTrigger.onTrue(&drivetrainFollowKeyboard)->onTrue(&lookMouse);
        startBeybladeKey.onTrue(&beybladeKeyboard)->onTrue(&lookMouse);

        controllerDrivePointForwardTrigger.onTrue(&drivetrainFollowJoystick);
        controllerDriveNoSpinTrigger.onTrue(&noSpinDriveCommand);
        controllerDriveBeybladeTrigger.onTrue(&beybladeJoystick);

        controllerAutoFireTrigger.onTrue(&autoFire);
        controllerLookJoystickTrigger.onTrue(&lookJoystick);
        controllerLookJoystickOffsetTrigger.onTrue(&lookJoystickOffset);

        isStopped = false;
    }

    bool rescheduleMoveJoystick = false;

    bool rescheduleLookJoystick = false;
    bool rescheduleLookJoystickOffset = false;
    bool rescheduleLookMouse = false;

    void update() override {
        if (isStopped) return;

        for (Trigger* trigger : triggers) {
            trigger->update();
        }

        rescheduleMoveJoystick = drivetrain.isInControllerMode;

        rescheduleLookJoystick = drivers->commandScheduler.isCommandScheduled(&lookJoystick);
        rescheduleLookJoystickOffset = drivers->commandScheduler.isCommandScheduled(&lookJoystickOffset);
        rescheduleLookMouse = drivers->commandScheduler.isCommandScheduled(&lookMouse);

        if (!drivers->refWrapper.inGame()) {
            stopFlywheelTrigger.update();
        }
    }

    void stopForImuRecal() override {
        drivers->commandScheduler.addCommand(&stopGimbal);
        drivers->commandScheduler.addCommand(&shooterStop);
        drivers->commandScheduler.addCommand(&stopDriveCommand);
        drivers->commandScheduler.addCommand(&indexerStop);
        isStopped = true;
    }

    void resumeAfterImuRecal() override {
        isStopped = false;
        gimbal.clearBuildup();
        gimbal.reZeroYaw();
        // Keyboard drive is the fallback; it must not replace a controller drive that was in use.
        if (rescheduleMoveJoystick)
            drivers->commandScheduler.addCommand(&drivetrainFollowJoystick);
        else
            drivers->commandScheduler.addCommand(&drivetrainFollowKeyboard);

        if (rescheduleLookJoystick) drivers->commandScheduler.addCommand(&lookJoystick);
        if (rescheduleLookJoystickOffset) drivers->commandScheduler.addCommand(&lookJoystickOffset);
        if (rescheduleLookMouse) drivers->commandScheduler.addCommand(&lookMouse);
        drivers->commandScheduler.addCommand(&indexerIdle);
        update();
    }

    bool isStopped = true;

    src::Drivers* drivers;
    InfantryHardware hardware;

    subsystems::UISubsystem ui{drivers};
    subsystems::GimbalSubsystem gimbal{drivers, &hardware.yawMotor, &hardware.pitchMotor};
    subsystems::FlywheelSubsystem flywheel{drivers, &hardware.flywheelMotor1, &hardware.flywheelMotor2};
    subsystems::SingleIndexerSubsystem indexer{drivers, &hardware.indexMotor, false};  // no homing
    subsystems::DrivetrainSubsystem drivetrain{drivers, &hardware.driveMotor1, &hardware.driveMotor2, &hardware.driveMotor3, &hardware.driveMotor4};
    subsystems::ServoSubsystem servo{drivers, &hardware.servo};
    subsystems::JetsonSubsystem jetson{drivers, &gimbal, nullptr};
    subsystems::drivetrainOdometry odoUnit{&drivetrain, &gimbal};
    subsystems::OdometrySubsystem odo{drivers, &odoUnit, &gimbal};

    commands::InfantryDrawCommand draw{drivers, &ui, &gimbal, &flywheel, &indexer, &drivetrain, &servo, &odo};
    commands::AutoAimAndFireCommand autoFire{drivers, &gimbal, &indexer, &flywheel, &jetson, nullptr, nullptr, false};

    commands::JoystickMoveCommand lookJoystick{drivers, &gimbal};
    commands::JoystickMoveCommand lookJoystickOffset{drivers, &gimbal, true};
    commands::AutoAimAndFireCommand lookMouse{drivers, &gimbal, &indexer, &flywheel, &jetson, nullptr, nullptr, true};
    commands::GimbalStopCommand stopGimbal{drivers, &gimbal};

    commands::ShooterStartCommand shooterStart{drivers, &flywheel};
    commands::ShooterStopCommand shooterStop{drivers, &flywheel};

    commands::IndexerNBallsCommand indexerSingle{drivers, &indexer, 1, 20};
    commands::IndexerNBallsCommand indexer10Hz{drivers, &indexer, -1, 10};
    commands::IndexerNBallsCommand indexer20Hz{drivers, &indexer, -1, 20};
    commands::IndexerUnjamCommand indexerUnjam{drivers, &indexer};

    commands::IndexerStopCommand indexerStop{drivers, &indexer};
    commands::IndexerIdleCommand indexerIdle{drivers, &indexer};

    commands::DrivetrainDriveCommand peekRight{drivers, &drivetrain, &gimbal, commands::DriveMode::PEEK_RIGHT, commands::ControlMode::KEYBOARD};
    commands::DrivetrainDriveCommand peekLeft{drivers, &drivetrain, &gimbal, commands::DriveMode::PEEK_LEFT, commands::ControlMode::KEYBOARD};
    commands::DrivetrainDriveCommand drivetrainFollowKeyboard{drivers, &drivetrain, &gimbal, commands::DriveMode::NO_SPIN, commands::ControlMode::KEYBOARD};
    commands::DrivetrainDriveCommand drivetrainFollowJoystick{drivers, &drivetrain, &gimbal, commands::DriveMode::NO_SPIN, commands::ControlMode::CONTROLLER};
    commands::DrivetrainDriveCommand beybladeJoystick{drivers, &drivetrain, &gimbal, commands::DriveMode::BEYBLADE, commands::ControlMode::CONTROLLER};
    commands::DrivetrainDriveCommand beybladeKeyboard{drivers, &drivetrain, &gimbal, commands::DriveMode::BEYBLADE, commands::ControlMode::KEYBOARD};
    commands::DrivetrainDriveCommand noSpinDriveCommand{drivers, &drivetrain, &gimbal, commands::DriveMode::NO_SPIN, commands::ControlMode::CONTROLLER};

    commands::DrivetrainStopCommand stopDriveCommand{drivers, &drivetrain};

    commands::OpenServoCommand openServo{drivers, &servo};
    commands::CloseServoCommand closeServo{drivers, &servo};

    Trigger controllerShootTrigger{drivers, Remote::Channel::WHEEL, -0.5};
    Trigger controllerUnjamTrigger{drivers, Remote::Channel::WHEEL, 0.5};
    Trigger keyboardUnjamTrigger{drivers, Remote::Key::Z};
    Trigger keyboardModifierTrigger{drivers, Remote::Key::CTRL};
    Trigger mouseAimTrigger{drivers, MouseButton::RIGHT};
    Trigger mouseShootTrigger{drivers, MouseButton::LEFT};
    Trigger mouseShootFastTrigger = mouseShootTrigger & keyboardModifierTrigger;
    Trigger mouseShootSingleTrigger = mouseShootTrigger & !keyboardModifierTrigger;

    Trigger scrollUpTrigger{drivers, MouseScrollDirection::UP};
    Trigger scrollDownTrigger{drivers, MouseScrollDirection::DOWN};

    Trigger keyboardUITrigger{drivers, Remote::Key::G};

    Trigger keyboardPeekLeftTrigger{drivers, Remote::Key::Q};
    Trigger keyboardPeekRightTrigger{drivers, Remote::Key::E};
    Trigger keyboardPeekNoneTrigger = !(keyboardPeekLeftTrigger | keyboardPeekRightTrigger);

    Trigger controllerDrivePointForwardTrigger{drivers, Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::UP};
    Trigger controllerDriveNoSpinTrigger{drivers, Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::MID};
    Trigger controllerDriveBeybladeTrigger{drivers, Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::DOWN};

    Trigger controllerAutoFireTrigger{drivers, Remote::Switch::LEFT_SWITCH, Remote::SwitchState::UP};
    Trigger controllerLookJoystickTrigger{drivers, Remote::Switch::LEFT_SWITCH, Remote::SwitchState::MID};
    Trigger controllerLookJoystickOffsetTrigger{drivers, Remote::Switch::LEFT_SWITCH, Remote::SwitchState::DOWN};

    Trigger keyboardStopBeybladeTrigger{drivers, Remote::Key::X};
    Trigger keyboardBeybladeSpinPriorityTrigger{drivers, Remote::Key::C};
    Trigger keyboardBeybladeMovePriorityTrigger{drivers, Remote::Key::V};
    Trigger startBeybladeKey = keyboardBeybladeSpinPriorityTrigger | keyboardBeybladeMovePriorityTrigger | scrollUpTrigger | scrollDownTrigger;

    Trigger stopFlywheelTrigger =
        controllerUnjamTrigger | keyboardUnjamTrigger;  // not in triggers[]: during a match only turning the remote off stops the flywheels

    Trigger* triggers[24] = {
        &controllerLookJoystickTrigger,
        &controllerLookJoystickOffsetTrigger,
        &keyboardPeekLeftTrigger,
        &keyboardPeekRightTrigger,
        &keyboardPeekNoneTrigger,
        &controllerDrivePointForwardTrigger,
        &controllerDriveNoSpinTrigger,
        &controllerDriveBeybladeTrigger,
        &controllerShootTrigger,
        &controllerUnjamTrigger,
        &keyboardModifierTrigger,
        &keyboardUnjamTrigger,
        &controllerAutoFireTrigger,
        &mouseShootTrigger,
        &mouseShootSingleTrigger,
        &mouseShootFastTrigger,
        &mouseAimTrigger,
        &keyboardStopBeybladeTrigger,
        &keyboardBeybladeSpinPriorityTrigger,
        &keyboardBeybladeMovePriorityTrigger,
        &scrollUpTrigger,
        &scrollDownTrigger,
        &startBeybladeKey,
        &keyboardUITrigger};
};

}  // namespace robots