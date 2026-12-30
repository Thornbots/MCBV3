#pragma once
constexpr float VOLT_MAX = 24;     // V
constexpr float lat = .008;
constexpr float DT = .001;
constexpr int Q_SIZE = lat / DT;

#if defined(HERO)
constexpr float C = 0.07;  // N-m-s/rad
constexpr float J = 0.07;  // kg-m^2
constexpr float UK = 0.2;  // N-m

constexpr float KB = 0.4538;                                       // V-s/rad
constexpr float KT = 0.4414;                                       // N-m/A
constexpr float RA = .5592;                                        // ohm
constexpr float RATIO = 54.0 / 24.0;
constexpr float KP = 8.5;                                           // sec^-1
constexpr float THETA_DOT_BREAK = 10;                              // rad/s
constexpr float A_DECEL = 0.5 * VOLT_MAX * KT * RATIO / (J * RA);

constexpr float A_SCALE = 0.9;

constexpr float KDT = -0.1;
constexpr float KDT_REV = -0.1;

constexpr float KPV = .1;         // A-s/rad
constexpr float KIV = 10;          // A/rad
constexpr float IV_MAX = 0.8 / KIV;  // rad

constexpr float INT_THRESH = VOLT_MAX * 0.65;  // V
constexpr float TAKEBACK = 0.1;
constexpr float CURRENT_MAX = 20;  // A
constexpr float VELO_MAX = 9;  // rad/s

#elif defined(SENTRY)
constexpr float C = 0.12;                                          // N-m-s/rad
constexpr float J = 0.04;// kg-m^2
constexpr float UK = 0;                                          // N-m
constexpr float KB = 0.4538;                                       // V-s/rad
constexpr float KT = 0.4414;                                       // N-m/A
constexpr float RA = 0.5592;                                       // ohm
constexpr float RATIO = 54/27.0f;
constexpr float KP = 11;                                            // sec^-1
constexpr float THETA_DOT_BREAK = 10;                              // rad/s
constexpr float A_DECEL = 0.4 * VOLT_MAX * KT * RATIO / (J * RA);

constexpr float A_SCALE = 0.9;

constexpr float KDT = -0.2;
constexpr float KDT_REV = -0.2;

constexpr float KPV = 1.8;                       // A-s/rad
constexpr float KIV = 5;                         // A/rad
constexpr float IV_MAX = 1 / KIV;                // rad
constexpr float TWIST_DAMPING = 0.5;
constexpr float TWIST_HZ = 1;                    // above this is twist, below it is chassis spin
constexpr float TWIST_MAX = 1;                   // rad/s, bounds the kick from a spin reset
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.1;
constexpr float CURRENT_MAX = 20;  // A
constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s

#elif defined(INFANTRY)

constexpr float C = 0.12;  // N-m-s/rad
constexpr float J = 0.03;  // kg-m^2
constexpr float UK = 0.0;  // N-m

constexpr float KB = 0.4538;                                       // V-s/rad
constexpr float KT = 0.4414;                                       // N-m/A
constexpr float RA = .5592;                                        // ohm
constexpr float RATIO = 54.0 / 27.0;
constexpr float KP = 13;                                           // sec^-1
constexpr float THETA_DOT_BREAK = 10;                              // rad/s
constexpr float A_DECEL = 0.3 * VOLT_MAX * KT * RATIO / (J * RA);

constexpr float A_SCALE = 0.9;

constexpr float KDT = -0.1;
constexpr float KDT_REV = -0.1;

constexpr float KPV = 3.5;         // A-s/rad
constexpr float KIV = .1;          // A/rad
constexpr float IV_MAX = 3 / KIV;  // rad

constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.1;
constexpr float CURRENT_MAX = 10;  // A
constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s

#else
constexpr float C = 0.005;                                         // N-m-s/rad
constexpr float J = 0.028;                                         // kg-m^2
constexpr float UK = 0.03;                                         // N-m
constexpr float KB = 0.716;                                        // V-s/rad
constexpr float KT = 0.741;                                        // N-m/A
constexpr float RA = 8.705;                                        // ohm
constexpr float RATIO = 1;
constexpr float KP = 11.3;                                         // sec^-1
constexpr float THETA_DOT_BREAK = 999;                             // rad/s
constexpr float A_DECEL = 0.7 * VOLT_MAX * KT * RATIO / (J * RA);

constexpr float A_SCALE = 0.9;

constexpr float KDT = -0.47;
constexpr float KDT_REV = -0.7;

constexpr float KPV = 0.7;                     // A-s/rad
constexpr float KIV = 30;                      // A/rad
constexpr float IV_MAX = 2 / KIV;              // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.01;
constexpr float CURRENT_MAX = 20;  // A
constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s

#endif

#if defined(SENTRY)
constexpr float IV_LIMIT = IV_MAX;
#else
constexpr float IV_LIMIT = 1e9;  // the other robots do not enforce IV_MAX
constexpr float TWIST_DAMPING = 0, TWIST_HZ = 1, TWIST_MAX = 0;
#endif

constexpr float KSTATIC = (UK * RA) / (KT * RATIO);  // A
constexpr float KV = KB * RATIO;                     // V-s/rad
constexpr float KA = J / (KT * RATIO);               // A-s^2/rad
constexpr float KVISC = C / (KT * RATIO);            // A-s/rad
