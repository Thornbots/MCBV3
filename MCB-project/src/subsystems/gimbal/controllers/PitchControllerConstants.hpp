#pragma once
// Namespaced: YawControllerConstants.hpp uses the same names globally.
namespace subsystems::pitch {
constexpr float KB = 0.716;  // V-rad/s
constexpr float RA = 8.705;  // ohm

#if defined(HERO)

constexpr float RATIO = 4;         // unitless
constexpr float VOLT_MAX = 24;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s why are we even using this again???

// Position controller constants
constexpr float KP = 110;  // sec^-1

// Feedforward constants
constexpr float KSTATIC = 0.1;  // A
constexpr float KF = -.1;      //-0.001;                     // A

// Velocity feedback
constexpr float KPV = .0;                      // 0.3                  // A-s/rad
constexpr float KIV = 1;                        // 2                 // A/rad
constexpr float IV_MAX = 0.1;                   // units TBD
constexpr float INT_THRESH = VOLT_MAX * 0.85l;  // V
constexpr float TAKEBACK = 0.01;                // unitless
#elif defined(SENTRY)

constexpr float RATIO = 3;         // unitless
constexpr float VOLT_MAX = 10;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s^2

// Position controller constants
// Tuned in README.md#control-sim
constexpr float KP = 30;  // sec^-1

// Feedforward constants
constexpr float KSTATIC = 0.05;  // A
constexpr float KF = -0.2;       // A, holds up the nose-heavy head

// Velocity feedback
constexpr float KPV = 0.1;                    // A-s/rad
constexpr float KIV = 0;                        // 2                 // A/rad
constexpr float IV_MAX = 1; //1.5 / KIV;             // A
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.05;                // unitless
#elif defined(INFANTRY)

constexpr float RATIO = 3;         // unitless
constexpr float VOLT_MAX = 10;   // V
constexpr float ACCEL_MAX = 3200.0;  // rad/s^2

// Position controller constants
constexpr float KP = 80;  // sec^-1

// Feedforward constants
constexpr float KSTATIC = 0.05;  // A
constexpr float KF = 0.16;      //-0.001;                     // A

// Velocity feedback
constexpr float KPV = 0;                      // 0.3                  // A-s/rad
constexpr float KIV = 0;                        // 2                 // A/rad
constexpr float IV_MAX = 1; //1.5 / KIV;             // A
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.05;                // unitless
#else

constexpr float RATIO = 1;         // unitless
constexpr float VOLT_MAX = 22.2;   // V
constexpr float ACCEL_MAX = 40.0;  // rad/s

// Position controller constants
constexpr float KP = 15;  // sec^-1

// Feedforward constants
constexpr float KSTATIC = 0.1;  // A
constexpr float KF = 0.05;      //-0.001;                     // A

// Velocity feedback
constexpr float KPV = 0.5;                      // 0.3                  // A-s/rad
constexpr float KIV = 6;                        // 2                 // A/rad
constexpr float IV_MAX = 0.1;                   // units TBD
constexpr float INT_THRESH = VOLT_MAX * 0.85l;  // V
constexpr float TAKEBACK = 0.01;                // unitless
#endif

// calculated from existing constants or robot independent (put after ifdef)
constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s
constexpr float KV = KB * RATIO;                     // V-s/rad
}  // namespace subsystems::pitch
