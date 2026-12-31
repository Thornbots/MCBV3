#pragma once
#include "tap/algorithms/smooth_pid.hpp"
constexpr static int INDEXER_MOTOR_MAX_SPEED = 18000;


constexpr static float AUTO_UNJAM_TORQUE_THRES = 4000;  // raw motor feedback
constexpr static float AUTO_UNJAM_TIME_UNDER_THRESH = 0.5;      // s
constexpr static float AUTO_UNJAM_TIME_UNJAMMING = 0.1;         // s

constexpr static float HOMING_TIMEOUT = 8;  // s, then give up homing
constexpr static float HOMING_BALLS_PER_SECOND = -0.25;  // negative: homing turns backwards onto the stop


#if defined(HERO)
constexpr static int NUM_CHAMBERS = 1; // the wheel has 8, but hero indexes differently
constexpr static float GEAR_RATIO = 36.0f;
constexpr static float REV_PER_BALL = 42.0f / (50.0f * 3.1415926353f) * 2.0f; // estimate, not calibrated
constexpr static float REV_PER_BALL_BOTTOM = 1;
constexpr static float LOAD_BALL_PER_SECOND = 5.0f;
constexpr static float UNJAM_BALL_PER_SECOND = -8.0f;
constexpr static tap::algorithms::SmoothPidConfig PID_CONF_INDEX = {5, 0, 0, 0, 8000, 1, 0, 1, 0, 10, 0};
constexpr static float INITIAL_INDEX_OFFSET = 0;
constexpr static float INDEXING_EXTRA_TIME = 0.1; // s
#elif defined(SENTRY)
constexpr static int NUM_CHAMBERS = 8;
constexpr static float GEAR_RATIO = 36.0f;
constexpr static float REV_PER_BALL = GEAR_RATIO / NUM_CHAMBERS;
constexpr static float UNJAM_BALL_PER_SECOND = -1.0f;
constexpr static tap::algorithms::SmoothPidConfig PID_CONF_INDEX = {5, 0, 0, 0, 8000, 1, 0, 1, 0, 10, 0};
constexpr static float INITIAL_INDEX_OFFSET = 0.20f; // shots
#elif defined(INFANTRY)
constexpr static int NUM_CHAMBERS = 8;
constexpr static float GEAR_RATIO = 36.0f;
constexpr static float REV_PER_BALL = GEAR_RATIO / NUM_CHAMBERS;
constexpr static float UNJAM_BALL_PER_SECOND = -1.0f;
constexpr static tap::algorithms::SmoothPidConfig PID_CONF_INDEX = {5, 0, 0, 0, 8000, 1, 0, 1, 0, 10, 0};
constexpr static float INITIAL_INDEX_OFFSET = 0.20f; // shots
#else
constexpr static int NUM_CHAMBERS = 7;
constexpr static float GEAR_RATIO = 36.0f;
constexpr static float REV_PER_BALL = GEAR_RATIO / NUM_CHAMBERS;
constexpr static float UNJAM_BALL_PER_SECOND = -1.0f;
constexpr static tap::algorithms::SmoothPidConfig PID_CONF_INDEX = {5, 0, 0, 0, 8000, 1, 0, 1, 0, 10, 0};
#endif

#ifndef HERO
constexpr static float REV_PER_BALL_BOTTOM = 0;
constexpr static float LOAD_BALL_PER_SECOND = 0;
constexpr static float INDEXING_EXTRA_TIME = 0;
#endif
