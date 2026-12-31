#pragma once
// Namespaced: YawControllerConstants.hpp uses the same names globally.
namespace subsystems::pitch {
constexpr float KB = 0.716;  // V-s/rad
constexpr float RA = 8.705;  // ohm

#if defined(HERO)

constexpr float RATIO = 4;
constexpr float VOLT_MAX = 24;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s^2

constexpr float KP = 110;  // sec^-1

constexpr float KSTATIC = 0.1;  // A
constexpr float KF = -.1;      // A

constexpr float KPV = .0;                      // A-s/rad
constexpr float KIV = 1;                        // A/rad
constexpr float IV_MAX = 0.1;                   // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85l;  // V
constexpr float TAKEBACK = 0.01;
#elif defined(SENTRY)

constexpr float RATIO = 3;
constexpr float VOLT_MAX = 10;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s^2

constexpr float KP = 30;  // sec^-1

constexpr float KSTATIC = 0.05;  // A
constexpr float KF = -0.2;       // A, holds up the nose-heavy head

constexpr float KPV = 0.1;                    // A-s/rad
constexpr float KIV = 0;                        // A/rad
constexpr float IV_MAX = 1; // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.05;
#elif defined(INFANTRY)

constexpr float RATIO = 3;
constexpr float VOLT_MAX = 10;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s^2

constexpr float KP = 80;  // sec^-1

constexpr float KSTATIC = 0.05;  // A
constexpr float KF = 0.16;      // A

constexpr float KPV = 0;                      // A-s/rad
constexpr float KIV = 0;                        // A/rad
constexpr float IV_MAX = 1; // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.05;
#else

constexpr float RATIO = 1;
constexpr float VOLT_MAX = 22.2;   // V
constexpr float ACCEL_MAX = 40.0;  // rad/s^2

constexpr float KP = 15;  // sec^-1

constexpr float KSTATIC = 0.1;  // A
constexpr float KF = 0.05;      // A

constexpr float KPV = 0.5;                      // A-s/rad
constexpr float KIV = 6;                        // A/rad
constexpr float IV_MAX = 0.1;                   // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85l;  // V
constexpr float TAKEBACK = 0.01;
#endif

constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s
constexpr float KV = KB * RATIO;                     // V-s/rad
}  // namespace subsystems::pitch
