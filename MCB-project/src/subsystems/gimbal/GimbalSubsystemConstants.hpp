#pragma once
#include "util/BaseTilt.hpp"
// Positive pitch is down: MAX_PITCH_UP limits looking down and MAX_PITCH_DOWN looking up.
constexpr static float PI_CONST = 3.14159;
constexpr static int YAW_MOTOR_MAX_VOLTAGE = 24000;
// s; must match the 1 ms control refresh in main.cpp and the hosted scheduler
static constexpr float dt = 0.001f;
static constexpr int PITCH_DIST_RANGE = 0;

static constexpr float MOUSE_YAW_PROPORTIONAL = -0.00008;
static constexpr float MOUSE_PITCH_PROPORTIONAL = 0.00005;

static constexpr float CONTROLLER_YAW_PROPORTIONAL = -0.005;
static constexpr float CONTROLLER_PITCH_PROPORTIONAL = -0.005;

static constexpr float PITCH_RECAL_THRESHOLD = -0.5;
static constexpr float PITCH_MAPPING_THRESHOLD = 0.5;
static constexpr float RECAL_HOLD_TIME = 3000; // ms
static constexpr float MAPPING_HOLD_TIME = 5000; // ms

#if defined(HERO)
constexpr static int YAW_MOTOR_MAX_SPEED = 1000;

static constexpr float MAX_PITCH_UP = PI_CONST / 180 * 55;  // the head stops mechanically at 45 degrees
static constexpr float MAX_PITCH_DOWN = PI_CONST / 180 * 30;

static constexpr float YAW_OFFSET = 0;

static constexpr float PITCH_OFFSET = (0.01 ) * PI_CONST;  // rad

static constexpr float SECOND_PITCH_OFFSET = 0.85f;  // rad; looks down to fit the sizing box

static constexpr float YAW_TOTAL_RATIO = 32319.0f / 748.0f;  // rotor turns per yaw turn
static constexpr bool YAW_RECONNECT_KEEPS_SPEED = true;

static constexpr int YAW_DIST_RANGE = 18000;

static constexpr float PITCH_RATIO = 4.0f;
static constexpr bool PITCH_HOLDS_WORLD = true;

#elif defined(SENTRY)
constexpr static int YAW_MOTOR_MAX_SPEED = 1000;

static constexpr float MAX_PITCH_UP = PI_CONST / 180 * 20;
static constexpr float MAX_PITCH_DOWN = PI_CONST / 180 * 5;

static constexpr float YAW_OFFSET = 7*PI/4;

static constexpr float PITCH_OFFSET = -0.26f;  // rad

static constexpr float SECOND_PITCH_OFFSET = 0.1f;

static constexpr float YAW_TOTAL_RATIO = 32319.0f / 748.0f;  // rotor turns per yaw turn
static constexpr bool YAW_RECONNECT_KEEPS_SPEED = true;

static constexpr int YAW_DIST_RANGE = 18000;

static constexpr float PITCH_RATIO = 3.0f;

// Barrel forward at zero pitch, in BMI088 axes; the board's mount is not verified on the robot.
static constexpr float IMU_BARREL_FORWARD[3] = {1.0f, 0.0f, 0.0f};
// -1: positive encoder pitch points the barrel down.
static constexpr float PITCH_UP_SIGN = -1.0f;
static constexpr BaseTiltTuning BASE_TILT{2.0f, 30.0f, PI_CONST / 180 * 5};
// Chicken mode; the pitch gains also suit false (README.md#base-tilt).
static constexpr bool PITCH_HOLDS_WORLD = true;

#elif defined(INFANTRY)
constexpr static int YAW_MOTOR_MAX_SPEED = 1000;

static constexpr float MAX_PITCH_UP = PI_CONST / 180 * 20;
static constexpr float MAX_PITCH_DOWN = PI_CONST / 180 * 5;

static constexpr float YAW_OFFSET = 0.0f;

static constexpr float PITCH_OFFSET = 1.26;  // rad

static constexpr float SECOND_PITCH_OFFSET = 0.08 * PI_CONST;

static constexpr float YAW_TOTAL_RATIO = 32319.0f / 748.0f;  // rotor turns per yaw turn
// Starting at the measured speed overshoots further on a spinning chassis.
static constexpr bool YAW_RECONNECT_KEEPS_SPEED = false;

static constexpr int YAW_DIST_RANGE = 16384 / 4;  // 5 A

static constexpr float PITCH_RATIO = 3.0f;
static constexpr bool PITCH_HOLDS_WORLD = true;

#else
constexpr static int YAW_MOTOR_MAX_SPEED = 1000;

// mechanical stop at 17 degrees
static constexpr float MAX_PITCH_UP = PI_CONST / 180 * 15;
// mechanical stop at 20 degrees
static constexpr float MAX_PITCH_DOWN = PI_CONST / 180 * 18;

static constexpr float YAW_OFFSET = 3 * PI_CONST / 4;

static constexpr float YAW_TOTAL_RATIO = 1.0f;  // rotor turns per yaw turn
static constexpr bool YAW_RECONNECT_KEEPS_SPEED = false;

static constexpr float PITCH_OFFSET = -0.48 * PI_CONST;  // rad

static constexpr float SECOND_PITCH_OFFSET = 0.08 * PI_CONST;

static constexpr int YAW_DIST_RANGE = 18000;

static constexpr float PITCH_RATIO = 1.0f;
static constexpr bool PITCH_HOLDS_WORLD = true;

#endif