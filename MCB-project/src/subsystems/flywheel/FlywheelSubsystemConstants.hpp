#pragma once
#include "tap/algorithms/smooth_pid.hpp"

// Referee muzzle speed trim (README.md#muzzle-speed-trim): RPM scale range and EMA weight.
constexpr static float MUZZLE_TRIM_MIN_SCALE = 0.70f;
constexpr static float MUZZLE_TRIM_MAX_SCALE = 1.05f;
constexpr static float MUZZLE_TRIM_ALPHA = 0.3f;

#if defined(HERO)
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 4600;  //6400=15m/s, 4500=11m/s, 4600=11.5m/s
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#elif defined(SENTRY)
// 6000 RPM measured about 26 m/s (2026-12-13), over the 25 m/s limit and the planner's
// 22 m/s. Speed scales with RPM: 6000 * 22 / 26 ~= 5100. Re-measure after changes.
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 5100;
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#elif defined(INFANTRY)
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 6000; 
constexpr static int FLYWHEEL_RADIUS_MM = 60;
#else
constexpr static int FLYWHEEL_MOTOR_MAX_RPM = 8333; 
constexpr static int FLYWHEEL_RADIUS_MM = 40;
#endif

constexpr static tap::algorithms::SmoothPidConfig PID_CONF_FLYWHEEL = {30, 0.1, 0, 10.0, 12000, 1, 0, 1, 0, 50, 0}; //from our own testing, used before arc26
// constexpr static tap::algorithms::SmoothPidConfig PID_CONF_FLYWHEEL = {14.0106f, 31.6228f, 0, 10.0, 12000, 1, 0, 1, 0, 50, 0}; //from uw, used in arc26