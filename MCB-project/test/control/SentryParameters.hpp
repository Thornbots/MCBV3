// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// Every mass, inertia, centre of mass and sensor pose the control sim uses, with
// its source, so better CAD drops in here. ROS axes at zero pitch: x along the
// barrel, y left, z up. kg, m, kg m^2.
namespace control_sim::sentry {
struct Body {
    double mass, x, y, z;                    // centre of mass from the joint origin
    double ixx, iyy, izz, ixy, ixz, iyz;     // about the centre of mass, URDF signs
};

// CAD low-res: Onshape export of 2026-10-26, sim/urdf/sentry_v2/sentry_v2.urdf. Its
// masses are not trusted: links sum to about 9 kg, the robot is 15.68 kg, and the fits
// need 0.2-0.6 N m nose-down where this gives 0.16.
constexpr Body kPitchLink{1.50713, 0.010768, 0.0962738, 0.0354966,       // link head_pitch
                          0.0122617, 0.00704508, 0.0138715, -0.000502495, -0.00026901, -0.000299065};
constexpr Body kYawLink{1.30869, -0.0234968, -0.0318138, 0.047578,       // link head
                        0.0139946, 0.00794943, 0.0147945, -0.00384816, 0.00145733, 0.00206302};
constexpr double kPitchPivotHeight = 0.136;   // CAD low-res: above the yaw bearing
constexpr double kRobotMass = 15.68;          // measured, ChassisControllerConstants.hpp
constexpr double kChassisYawInertia = 0.474;  // system identification, same file

// Barrel forward in BMI088 axes: assumed, never checked on the robot (ROBOT_TESTS).
constexpr double kImuBarrelForward[3] = {1, 0, 0};

// Derived about the joint axes.
constexpr double kPitchInertia = kPitchLink.iyy +
    kPitchLink.mass * (kPitchLink.x * kPitchLink.x + kPitchLink.z * kPitchLink.z);
constexpr double kPitchYawProduct = -kPitchLink.iyz + kPitchLink.mass * kPitchLink.y * kPitchLink.z;
constexpr double kPitchGravity = kPitchLink.mass * 9.81 * kPitchLink.x;  // N m, nose-down
constexpr double kYawInertia = kYawLink.izz + kPitchLink.izz +
    kYawLink.mass * (kYawLink.x * kYawLink.x + kYawLink.y * kYawLink.y) +
    kPitchLink.mass * (kPitchLink.x * kPitchLink.x + kPitchLink.y * kPitchLink.y);
}  // namespace control_sim::sentry
