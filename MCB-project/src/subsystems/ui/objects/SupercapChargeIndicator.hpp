#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"

using namespace subsystems;

class SupercapChargeIndicator : public GraphicsContainer {
public:
    SupercapChargeIndicator(DrivetrainSubsystem* drivetrain) : drivetrain(drivetrain) {
        addGraphicsObject(&arc);
        update();
    }

    void update() {
        arc.setHigher((getCurrentCharge() - MIN_CHARGE) / (MAX_CHARGE - MIN_CHARGE));
        arc.color = getCurrentColor();
    }

private:
    DrivetrainSubsystem* drivetrain;

    static constexpr float MIN_CHARGE = 20;    // J
    static constexpr float MAX_CHARGE = 1600;  // J
    float getCurrentCharge() {
        // TODO: read the real supercapacitors.
        return MAX_CHARGE;
    }

    UISubsystem::Color getCurrentColor() {
        return drivetrain->isInKeyboardMode ? UISubsystem::Color::CYAN : drivetrain->isInControllerMode ? UISubsystem::Color::PINK : UISubsystem::Color::BLACK;
    }

    LargeCenteredArc arc{true, 0};
};