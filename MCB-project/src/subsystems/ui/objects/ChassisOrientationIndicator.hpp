#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"

using namespace subsystems;

class ChassisOrientationIndicator : public GraphicsContainer {
public:
    ChassisOrientationIndicator(bool showPlsSpin, src::Drivers* drivers, GimbalSubsystem* gimbal, DrivetrainSubsystem* drivetrain) : showPlsSpin(showPlsSpin), drivers(drivers), gimbal(gimbal), drivetrain(drivetrain) {
        addGraphicsObject(&front);
        addGraphicsObject(&side);

        if(showPlsSpin){
            addGraphicsObject(&plsSpinText);
        }
    }

    void update() {
        uint16_t heading = static_cast<uint16_t>(gimbal->getYawEncoderValue() * 180 / PI + YAW_OFFSET);
        // Degrees: 0 is forward, 90 is right.

        front.startAngle = heading - INNER_ARC_LEN / 2;
        UISubsystem::fixAngle(&front.startAngle);
        front.endAngle = front.startAngle + INNER_ARC_LEN;


        side.setHidden(!drivetrain->isPeeking);
#if defined(INFANTRY)
        side.startAngle = (drivetrain->isPeekingLeft ? 90 : 270) + heading - INNER_ARC_LEN / 2;
        UISubsystem::fixAngle(&side.startAngle);
        side.endAngle = side.startAngle + INNER_ARC_LEN;

        float angleRadians = (drivetrain->isPeekingLeft ? PI/2 : 3*PI/2) + gimbal->getYawEncoderValue();
        side.cx = front.cx - 2*side.width*sin(angleRadians);
        side.cy = front.cy - 2*side.width*cos(angleRadians);
#else
        side.startAngle = (drivetrain->isPeekingLeft ? 270 : 90) + heading - INNER_ARC_LEN / 2;
        UISubsystem::fixAngle(&side.startAngle);
        side.endAngle = side.startAngle + INNER_ARC_LEN;
#endif


        if(drivers->refWrapper.isBlue())
            side.color = UISubsystem::Color::CYAN;
        else
            side.color = UISubsystem::Color::PINK;

        if(showPlsSpin){
            plsSpinText.setHidden(drivetrain->isPeeking || drivetrain->isBeyblading);

            plsSpinText.x = UISubsystem::HALF_SCREEN_WIDTH - plsSpinText.width/2;
        }
    }



    static constexpr float YAW_OFFSET = 2*360;     // degrees; keeps headings positive for the uint16 arc angles

private:
    bool showPlsSpin;
    src::Drivers* drivers;
    GimbalSubsystem* gimbal;
    DrivetrainSubsystem* drivetrain;

    static constexpr uint16_t THICKNESS = 2;
    static constexpr uint16_t INNER_SIZE = 120;
    static constexpr uint16_t INNER_ARC_LEN = 40;  // degrees
    static constexpr uint16_t OUTER_SIZE = 180;
    static constexpr uint16_t OUTER_ARC_LEN = 30;  // degrees

    Arc front{UISubsystem::Color::RED_AND_BLUE, UISubsystem::HALF_SCREEN_WIDTH, UISubsystem::HALF_SCREEN_HEIGHT, INNER_SIZE, INNER_SIZE, 0, 90, THICKNESS};
    Arc side{UISubsystem::Color::RED_AND_BLUE, UISubsystem::HALF_SCREEN_WIDTH, UISubsystem::HALF_SCREEN_HEIGHT, INNER_SIZE, INNER_SIZE, 0, 90, THICKNESS};

    static constexpr uint16_t TEXT_HEIGHT = 60;
    static constexpr uint16_t TEXT_Y = 830;
    static constexpr uint16_t TEXT_THICKNESS = 5;
    StringGraphic plsSpinText{UISubsystem::Color::PINK, "Pls spin", 0, TEXT_Y, TEXT_HEIGHT, TEXT_THICKNESS};

};