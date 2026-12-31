// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// kg, m, kg m^2. ROS axes at zero pitch: x along the barrel, y left, z up.
namespace control_sim::sentry {
struct Body {
    double mass, x, y, z;                    // centre of mass from the joint origin
    double ixx, iyy, izz, ixy, ixz, iyz;     // about the centre of mass, URDF signs
};

// Low-resolution CAD export; its masses are not trusted, so the fits override them.
constexpr Body kPitchLink{1.50713, 0.010768, 0.0962738, 0.0354966,       // link head_pitch
                          0.0122617, 0.00704508, 0.0138715, -0.000502495, -0.00026901, -0.000299065};
constexpr Body kYawLink{1.30869, -0.0234968, -0.0318138, 0.047578,       // link head
                        0.0139946, 0.00794943, 0.0147945, -0.00384816, 0.00145733, 0.00206302};
constexpr double kPitchPivotHeight = 0.136;   // above the yaw bearing
constexpr double kRobotMass = 15.68;
constexpr double kChassisYawInertia = 0.474;

// Assumed, never checked on the robot.
constexpr double kImuBarrelForward[3] = {1, 0, 0};

constexpr double kPitchInertia = kPitchLink.iyy +
    kPitchLink.mass * (kPitchLink.x * kPitchLink.x + kPitchLink.z * kPitchLink.z);
constexpr double kPitchYawProduct = -kPitchLink.iyz + kPitchLink.mass * kPitchLink.y * kPitchLink.z;
constexpr double kPitchGravity = kPitchLink.mass * 9.81 * kPitchLink.x;  // N m, nose-down
constexpr double kYawInertia = kYawLink.izz + kPitchLink.izz +
    kYawLink.mass * (kYawLink.x * kYawLink.x + kYawLink.y * kYawLink.y) +
    kPitchLink.mass * (kPitchLink.x * kPitchLink.x + kPitchLink.y * kPitchLink.y);
}  // namespace control_sim::sentry
