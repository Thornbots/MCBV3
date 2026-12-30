#pragma once

#include "modm/math/geometry/vector.hpp"

static constexpr float YAW_OUT_SHOOT_THRESH = PI / 3;
static constexpr float MAX_SHOOT_DIST = 3.0f;

static constexpr float YAW_CLOSE = 0.01f;


#if defined(INFANTRY)

static constexpr float cameraXoffset = -.0325;
static constexpr float cameraYoffset = 131.826/1000;
static constexpr float cameraZoffset = 44.55/1000;

static constexpr float initialShotVelocity = 22.0;           // m/s

static constexpr float H = 9.95;   

static constexpr float PITCH_MULTIPLY_MIN = 0.0f;
static constexpr float PITCH_MULTIPLY_MAX = 0.25f;
static constexpr float PITCH_MULTIPLY_SCALE = 0.5f;

static constexpr float YAW_MULTIPLY_MIN = 0.0f;
static constexpr float YAW_MULTIPLY_MAX = 0.25f;
static constexpr float YAW_MULTIPLY_SCALE = 0.5f;

#elif defined(SENTRY)

static constexpr float cameraXoffset = -.0325;
static constexpr float cameraYoffset = 0.1;
static constexpr float cameraZoffset = 54.791/1000;


static constexpr float initialShotVelocity = 23.0;           // m/s

static constexpr float l = 0.02;
static constexpr float deltaTime = 0.0166;
static constexpr float H = 9.95;   

static constexpr float PITCH_MULTIPLY_MIN = 0.0f;
static constexpr float PITCH_MULTIPLY_MAX = 0.000005f;
static constexpr float PITCH_MULTIPLY_SCALE = 0.00000005f;

static constexpr float YAW_MULTIPLY_MIN = 0.0f;
static constexpr float YAW_MULTIPLY_MAX = 0.015f;
static constexpr float YAW_MULTIPLY_SCALE = 0.05f;


#elif defined(HERO)

static constexpr float cameraXoffset = -.0325;
static constexpr float cameraYoffset = 209.5/1000;
static constexpr float cameraZoffset = 48.3/1000;


static constexpr float initialShotVelocity = 11.0f;           // m/s

static constexpr float l = 0.05;
static constexpr float deltaTime = 0.033;
static constexpr float H = 9.95;   

static constexpr float PITCH_MULTIPLY_MIN = 0.0f;
static constexpr float PITCH_MULTIPLY_MAX = 0.25f;
static constexpr float PITCH_MULTIPLY_SCALE = 0.5f;

static constexpr float YAW_MULTIPLY_MIN = 0.0f;
static constexpr float YAW_MULTIPLY_MAX = 0.25f;
static constexpr float YAW_MULTIPLY_SCALE = 0.5f;


#else

static constexpr float cameraXoffset = -.0325;
static constexpr float cameraYoffset = .1279;
static constexpr float cameraZoffset = .04505;


static constexpr float initialShotVelocity = 24.0;           // m/s

static constexpr float l = 0.05;
static constexpr float deltaTime = 0.033;
static constexpr float H = 9.95;   

static constexpr float PITCH_MULTIPLY_MIN = 0.0f;
static constexpr float PITCH_MULTIPLY_MAX = 0.25f;
static constexpr float PITCH_MULTIPLY_SCALE = 0.5f;

static constexpr float YAW_MULTIPLY_MIN = 0.0f;
static constexpr float YAW_MULTIPLY_MAX = 0.25f;
static constexpr float YAW_MULTIPLY_SCALE = 0.5f;


#endif
