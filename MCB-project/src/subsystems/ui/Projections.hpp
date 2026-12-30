#pragma once

#include <cmath>
#include "subsystems/jetson/Ballistics.hpp"
#include "util/Vector3d.hpp"

class Projections {

public:

#if defined(HERO)
static constexpr float OFFSET_Y_ROBOT_TO_PITCH_PIVOT = 0;  // m, forward from the robot centre
static constexpr float OFFSET_Z_ROBOT_TO_PITCH_PIVOT = 0.75; // m, above the floor

static constexpr float OFFSET_X_PITCH_PIVOT_TO_VTM = 0; // m, right
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_VTM = 0.155; // m, forward
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_VTM = 0.0785; // m, up

static constexpr float OFFSET_X_PITCH_PIVOT_TO_BARREL = 0; // m, right
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_BARREL = 0.188; // m, forward
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_BARREL = 0; // m, up
#elif defined(SENTRY) || defined(INFANTRY)
static constexpr float OFFSET_Y_ROBOT_TO_PITCH_PIVOT = 0;  // m, forward from the robot centre

// From CAD. Never tune this to move the aim: a range-dependent miss belongs in
// SHOT_PITCH_DOWN_BIAS.
static constexpr float OFFSET_Z_ROBOT_TO_PITCH_PIVOT = 0.4035; // m, above the floor

static constexpr float OFFSET_X_PITCH_PIVOT_TO_VTM = 0; // m, right
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_VTM = 0.1212; // m, forward
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_VTM = 0.0882; // m, up

static constexpr float OFFSET_X_PITCH_PIVOT_TO_BARREL = -0.0019; // m, right: the bore is 1.9 mm left of the yaw axis in CAD
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_BARREL = 0.173; // m, forward to the bore front in CAD
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_BARREL = 0; // m, up
#else
static constexpr float OFFSET_Y_ROBOT_TO_PITCH_PIVOT = 0;  // m, forward from the robot centre
static constexpr float OFFSET_Z_ROBOT_TO_PITCH_PIVOT = 0.36; // m, above the floor

static constexpr float OFFSET_X_PITCH_PIVOT_TO_VTM = 0; // m, right
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_VTM = 0; // m, forward
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_VTM = 0; // m, up

static constexpr float OFFSET_X_PITCH_PIVOT_TO_BARREL = 0; // m, right
static constexpr float OFFSET_Y_PITCH_PIVOT_TO_BARREL = 0; // m, forward
static constexpr float OFFSET_Z_PITCH_PIVOT_TO_BARREL = 0; // m, up
#endif

#if defined(SENTRY) || defined(INFANTRY)
// rad, positive down: shots leave this far below where the solver aims.
#if defined(SENTRY)
// Fits only the current pitch gains: refit after changing them (README.md).
static constexpr float SHOT_PITCH_DOWN_BIAS = 0.024f;
#else
static constexpr float SHOT_PITCH_DOWN_BIAS = 0.042f;
#endif
// 1/m: rho*Cd*A/(2m) for a 3.2 g, 17 mm sphere with Cd 0.47; not fitted.
static constexpr float SHOT_DRAG_PER_METER = 0.02f;
#else
static constexpr float SHOT_PITCH_DOWN_BIAS = 0;
static constexpr float SHOT_DRAG_PER_METER = 0;
#endif

    static aim::BallisticModel ballisticModel(float speed) {
        return {speed, SHOT_DRAG_PER_METER, SHOT_PITCH_DOWN_BIAS,
            OFFSET_Y_PITCH_PIVOT_TO_BARREL, OFFSET_Z_PITCH_PIVOT_TO_BARREL,
            OFFSET_X_PITCH_PIVOT_TO_BARREL, 9.80665f};
    }

    // Robot space: robot centre, z = 0 at the floor. All spaces: x right, y forward, z up.
    // Apply pitch to the output.
    static Vector3d robotSpaceToPivotSpace(Vector3d& v){
        return Vector3d(v.getX(), v.getY() - OFFSET_Y_ROBOT_TO_PITCH_PIVOT, v.getZ() - OFFSET_Z_ROBOT_TO_PITCH_PIVOT);
    }

    
    // Pivot space: origin on the pitch axis.
    static Vector3d pivotSpaceToVtmSpace(Vector3d& v){
        return Vector3d(v.getX() - OFFSET_X_PITCH_PIVOT_TO_VTM, v.getY() - OFFSET_Y_PITCH_PIVOT_TO_VTM, v.getZ() - OFFSET_Z_PITCH_PIVOT_TO_VTM);
    }

    // Barrel space: origin where the shot leaves.
    static Vector3d pivotSpaceToBarrelSpace(Vector3d& v){
        return Vector3d(v.getX() - OFFSET_X_PITCH_PIVOT_TO_BARREL, v.getY() - OFFSET_Y_PITCH_PIVOT_TO_BARREL, v.getZ() - OFFSET_Z_PITCH_PIVOT_TO_BARREL);
    }

    static Vector3d barrelSpaceToPivotSpace(Vector3d& v){
        return Vector3d(OFFSET_X_PITCH_PIVOT_TO_BARREL - v.getX(), OFFSET_Y_PITCH_PIVOT_TO_BARREL - v.getY(), OFFSET_Z_PITCH_PIVOT_TO_BARREL - v.getZ());
    }

    // VTM space: origin at the camera. Constants from aruw's projection_utils.hpp.
    static Vector2d vtmSpaceToScreenSpace(Vector3d& v) {
        return Vector2d(923.4504870*v.getX()/v.getY() + 960, 951.2135278*v.getZ()/v.getY() + 540);
    }
};
