#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "subsystems/ui/Projections.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"
#include "util/Vector3d.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"
#include "subsystems/drivetrain/DrivetrainSubsystem.hpp"

#include "subsystems/drivetrain/DrivetrainSubsystemConstants.hpp"

using namespace subsystems;

class PeekingLines : public GraphicsContainer {
public:
    PeekingLines(DrivetrainSubsystem* drivetrain, GimbalSubsystem* gimbal) : gimbal(gimbal), drivetrain(drivetrain) {
        addGraphicsObject(&left);
        addGraphicsObject(&right);
    }

    void update() {
        if(drivetrain->isPeeking){
            
            Vector3d vs{MAGNITUDE, 0, 0};
            Vector3d temp;
            Vector3d temp2;
            Vector2d temp3;
            float xPositions[4];
            int h[] = {0, 0};
            for(int i=0; i<4; i++){
                temp = vs.rotateYaw(ANGLES[i] + gimbal->getYawEncoderValue()); 
                temp2 = Projections::robotSpaceToPivotSpace(temp);
                temp = Projections::pivotSpaceToVtmSpace(temp2);
                temp3 = Projections::vtmSpaceToScreenSpace(temp);
                xPositions[i] = temp3.getX();
                if(temp3.getX()<0) 
                    h[i/2]++;
                if(temp3.getX()>UISubsystem::SCREEN_WIDTH) 
                    h[i/2]++;
            }
            left.x = std::min(xPositions[0], xPositions[1]);
            left.width = xPositions[0]>xPositions[1] ? xPositions[0]-xPositions[1] : xPositions[1]-xPositions[0];
            right.x = std::min(xPositions[2], xPositions[3]);
            right.width = xPositions[2]>xPositions[3] ? xPositions[2]-xPositions[3] : xPositions[3]-xPositions[2];

            left.setHidden(h[0]>0);
            right.setHidden(h[1]>0);
        } else {
            left.hide();
            right.hide();
        }
    }

private:
    GimbalSubsystem* gimbal;
    DrivetrainSubsystem* drivetrain;

    // An enemy between ANGLE1 (in line with the wall) and ANGLE2 cannot hit us behind cover.
    static constexpr float ANGLE1 = PI / 2 - PEEK_RIGHT_AMT; // rad; 0 is directly to the side, PI/2 forward
    static constexpr float ANGLE2 = ANGLE1 + 0.06;
    static constexpr float ANGLES[4] = {ANGLE1, ANGLE2, PI-ANGLE1, PI-ANGLE2};
    static constexpr float MAGNITUDE = 0.3;

    static constexpr uint16_t BOTTOM_OFFSET = 0;
    static constexpr uint16_t HEIGHT = UISubsystem::SCREEN_HEIGHT;
    static constexpr uint16_t THICKNESS = 2;

    UnfilledRectangle left{UISubsystem::Color::CYAN, 0, BOTTOM_OFFSET, 0, HEIGHT, THICKNESS};
    UnfilledRectangle right{UISubsystem::Color::PURPLISH_RED, 0, BOTTOM_OFFSET, 0, HEIGHT, THICKNESS};

    
};