#pragma once
namespace odo{
constexpr static float PI_CONST = 3.14159;
constexpr static int ODO_MOTOR_MAX_VOLTAGE = 24000;
static constexpr float dt = 0.001f;


constexpr static int ODO_MOTOR_MAX_SPEED = 1000;

static constexpr float ODO_OFFSET = -0.25 + PI_CONST/2;

static constexpr int ODO_DIST_RANGE = 18000;

static constexpr float BOOT_YAW = 1.5707963267948966f;  // rad, both teams

}
