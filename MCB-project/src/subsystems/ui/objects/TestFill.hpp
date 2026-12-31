#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

using namespace subsystems;

class TestFill : public GraphicsContainer {
public:
    TestFill() {
        for (int i = 0; i < UISubsystem::SCREEN_WIDTH; i += 2 * R) {
            for (int j = 0; j < UISubsystem::SCREEN_HEIGHT; j += 2 * R) {
                addGraphicsObject(new UnfilledCircle(UISubsystem::Color::ORANGE, i + R, j + R, R, 5));
            }
        }
    }


private:
    static constexpr int R = 60;
};