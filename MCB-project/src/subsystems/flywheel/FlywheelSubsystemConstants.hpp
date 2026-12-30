#pragma once
#include "tap/algorithms/smooth_pid.hpp"

constexpr static float MUZZLE_TRIM_MIN_SCALE = 0.70f;
constexpr static float MUZZLE_TRIM_MAX_SCALE = 1.05f;
constexpr static float MUZZLE_TRIM_ALPHA = 0.3f;

#if defined(HERO)
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 4600;  // 4500 gave 11 m/s, 4600 gave 11.5 m/s
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#elif defined(SENTRY)
// 6000 RPM gave about 26 m/s, over the 25 m/s limit. Re-measure after changing the launcher.
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 5310;
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#elif defined(INFANTRY)
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 6000; 
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#else
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 8333; 
constexpr static int FLYWHEEL_RADIUS_MM = 40;
#endif

constexpr static tap::algorithms::SmoothPidConfig PID_CONF_FLYWHEEL = {30, 0.1, 0, 10.0, 12000, 1, 0, 1, 0, 50, 0};
