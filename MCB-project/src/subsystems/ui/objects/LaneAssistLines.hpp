#pragma once

#include "subsystems/ui/UISubsystem.hpp"
#include "subsystems/ui/Projections.hpp"
#include "util/ui/GraphicsContainer.hpp"
#include "util/ui/AtomicGraphicsObjects.hpp"
#include "util/Vector3d.hpp"

#include "subsystems/gimbal/GimbalSubsystem.hpp"

using namespace subsystems;

class LaneAssistLines : public GraphicsContainer {
public:
    LaneAssistLines(GimbalSubsystem* gimbal) : gimbal(gimbal) {
        addGraphicsObject(&left);
        addGraphicsObject(&right);
        addGraphicsObject(&number);
    }

    void update() {
        float pitch = gimbal->getPitchEncoderValue();
        Vector3d rightTop3 = Vector3d{ROBOT_RADIUS, FORWARD_DISTANCE, 0};
        Vector3d rightRef3 = Vector3d{ROBOT_RADIUS, FORWARD_DISTANCE - ROBOT_RADIUS, 0};
        Vector3d leftTop3 = Vector3d{-ROBOT_RADIUS, FORWARD_DISTANCE, 0};
        Vector3d leftRef3 = Vector3d{-ROBOT_RADIUS, FORWARD_DISTANCE - ROBOT_RADIUS, 0};

        Vector2d rightTop2 = project(rightTop3, pitch);
        if(rightTop2.getY()<0){
            left.hide();
            right.hide();
            return;
        }

        Vector2d rightRef2 = project(rightRef3, pitch);
        Vector2d leftTop2 = project(leftTop3, pitch);
        Vector2d leftRef2 = project(leftRef3, pitch);

        Vector2d rightBottom2 = getBottom(rightTop2, rightRef2);
        Vector2d leftBottom2 = getBottom(leftTop2, leftRef2);

        this->show();

        right.x1 = rightTop2.getX();
        right.y1 = rightTop2.getY();

        right.x2 = rightBottom2.getX();
        right.y2 = rightBottom2.getY();

        left.x1 = leftTop2.getX();
        left.y1 = leftTop2.getY();
        
        left.x2 = leftBottom2.getX();
        left.y2 = leftBottom2.getY();

        number._float = gimbal->getPitchEncoderValue();
        
    }


private:
    static constexpr float ROBOT_RADIUS = 0.3; // m
    static constexpr float FORWARD_DISTANCE = 1.2; // m

    static constexpr uint16_t THICKNESS = 2;

    GimbalSubsystem* gimbal;

    Line left{UISubsystem::Color::CYAN, 0, 0, 0, 0, THICKNESS};
    Line right{UISubsystem::Color::CYAN, 0, 0, 0, 0, THICKNESS};
    FloatGraphic number{UISubsystem::Color::CYAN, 0, 1630, 340, 60, 4};

    Vector2d project(Vector3d in, float pitch){
        Vector3d temp;
        Vector3d temp2;
        
        temp2 = Projections::robotSpaceToPivotSpace(in);
        temp = temp2.rotatePitch(pitch);
        temp2 = Projections::pivotSpaceToVtmSpace(temp);
        return Projections::vtmSpaceToScreenSpace(temp2);
    }

    Vector2d getBottom(Vector2d top, Vector2d ref){
        Vector2d diff = ref-top;
        float slope = diff.getY()/diff.getX();
        return Vector2d(top.getX() - top.getY() / slope, 0);
    }
};