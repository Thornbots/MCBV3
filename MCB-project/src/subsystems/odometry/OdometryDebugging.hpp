#pragma once

#include "subsystems/odometry/OdometrySubsystem.hpp"
#include "subsystems/ui/UISubsystem.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"

using namespace subsystems;


// Experimental and unverified: see README.md#infantry-drivetrain-odometry-experimental
class OdometryDebugging : public GraphicsContainer {
public:
    OdometryDebugging(src::Drivers* drivers, OdometrySubsystem* odometry) : drivers(drivers), odometry(odometry) {
        labels.setString("EXPERIMENTAL\nX:\nY:\nvX:\nvY");  // 30 characters at most
        labels.markToDraw();


        for (int i=0; i<4; i++)
        {
            values[i] = new FloatGraphic{UISubsystem::Color::GREEN, 0.0f, 870, 360, 80, 4};
            values[i]->color = (UISubsystem::Color::CYAN);
            values[i]->height = LINE_HEIGHT;
            values[i]->x = X_POSITION + 50;
            values[i]->y = Y_POSITION - LINE_HEIGHT*i;
            values[i]->thickness = THICKNESS;

            values[i]->markToDraw();
        }
    }

    void update() {
        values[0]->_float = odometry->odoUnit->getRawX();
        values[1]->_float = odometry->odoUnit->getRawY();
        values[2]->_float = odometry->odoUnit->getXVel();
        values[3]->_float = odometry->odoUnit->getYVel();
    }        


    
    static constexpr float PLACEHOLDER_ANGLE = 123;  // a special value for telling jetson that you weren't hit

private:
    src::Drivers* drivers;
    OdometrySubsystem* odometry;


    static constexpr uint16_t X_POSITION = 40;  //pixels
    static constexpr uint16_t Y_POSITION = 550; //pixels
    static constexpr uint16_t LINE_HEIGHT = 20; //pixels
    static constexpr uint16_t THICKNESS = 2;    //pixels

    // RefSerialData::Tx::GraphicColor color, const char* newString, uint16_t x, uint16_t y, uint16_t height, uint16_t thickness)
    StringGraphic labels{UISubsystem::Color::CYAN, "l1", X_POSITION, Y_POSITION + 3*LINE_HEIGHT + LINE_HEIGHT/2, LINE_HEIGHT, THICKNESS};
    FloatGraphic*  values[4];


};
