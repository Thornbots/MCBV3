#pragma once
#include "util/Pose2d.hpp"

namespace subsystems {
// KB, KT and RA are the M3508's.
constexpr float ROOT_2 = 1.414;
constexpr float KB = 0.02361;       // V-s/rad
constexpr float KT = 0.02299;       // N-m/A
constexpr float RA = 0.5592;        // ohm

constexpr float VOLT_MAX = 24;      // V

constexpr float MAX_POS_VEL = 1.7f;// m/s

#if defined(HERO)
constexpr float TRACKWIDTH = 0.504;      // m, not measured
constexpr float M = 18.774;                  // kg
constexpr float J = 0.4505;                  // kg-m^2, from system identification
constexpr float R_WHEEL = 0.06;  // m
constexpr float J_WHEEL = 0.000048223;          // kg-m^2
constexpr float C_MOTOR = 3.5e-4 * .02299;          // N-m-s/rad
constexpr float UK_MOTOR =  .25 *.02299;       // N-m
constexpr float COF_WHEEL = 0.9;


constexpr float GEAR_RATIO = 3591/187.0f;
constexpr float P_IDLE = 3;         // W
constexpr float P_FOS = 0.6;

constexpr float KP_V_XY = 1150;
constexpr float KP_V_ROT = 40;

constexpr float KI_V = 0 / .002;

constexpr float IV_MAX = 120;

constexpr float KP = 0;
constexpr float KI = 0.5f;
constexpr float BEYBLADE_DELAY = .25 ;  // s
constexpr float BBterm1 = 11.7075;
constexpr float BBterm2 = -3.3097;
constexpr float BBterm3 = -.1586;
constexpr float BBmax = 12;
constexpr float maxTorqueZ = 30;
constexpr float TREQSCALE = 0.7; // lower draws more power
#elif defined(SENTRY)
constexpr float TRACKWIDTH = 0.50038;      // m
constexpr float M = 15.68;                  // kg
constexpr float J = 0.474419;                  // kg-m^2, from system identification
constexpr float R_WHEEL = 0.094902;  // m
constexpr float J_WHEEL = 0.000048599;          // kg-m^2
constexpr float C_MOTOR = 4e-4 * .02299;          // N-m-s/rad
constexpr float UK_MOTOR = 0.17 * .02299;           // N-m
constexpr float COF_WHEEL = 0.9;

constexpr float GEAR_RATIO = 3591/187.0f;
constexpr float P_IDLE = 3;         // W
constexpr float P_FOS = 0.65;

constexpr float KP_V_XY = 575;
constexpr float KP_V_ROT = 70;

constexpr float KI_V = 0;

constexpr float IV_MAX = 120;

constexpr float KP = 2.0f;
constexpr float KI = 0.01f;
constexpr float BEYBLADE_DELAY = .25;  // s
constexpr float BBterm1 = 19.534;
constexpr float BBterm2 = -4.125;
constexpr float BBterm3 = 0.0314;
constexpr float BBmax = 19.5;
constexpr float maxTorqueZ = 15;
constexpr float TREQSCALE = 0.45;
#elif defined(INFANTRY)
constexpr float TRACKWIDTH = 0.504;      // m, not measured
constexpr float M = 14.8;                  // kg
constexpr float J = 0.4237;                  // kg-m^2, from system identification
constexpr float R_WHEEL = 0.06;  // m
constexpr float J_WHEEL = 0.000048223;          // kg-m^2
constexpr float C_MOTOR = 4e-4 * .02299;          // N-m-s/rad
constexpr float UK_MOTOR =  .17 *.02299;           // N-m
constexpr float COF_WHEEL = 0.9;

constexpr float GEAR_RATIO = 3591.0f/187.0f;
constexpr float P_IDLE = 2.7;         // W
constexpr float P_FOS = 1.0;

constexpr float KP_V_XY = 1150;
constexpr float KP_V_ROT = 40;

constexpr float KI_V = 0 / .002;

constexpr float IV_MAX = 120;

constexpr float KP = 0;
constexpr float KI = 0.5f;
constexpr float BEYBLADE_DELAY = .25;  // s
constexpr float BBterm1 = 11.9571;
constexpr float BBterm2 = -3.4249;
constexpr float BBterm3 = -.1586;
constexpr float BBmax = 12;
constexpr float maxTorqueZ = 30;
constexpr float TREQSCALE = 0.7;
#else
constexpr float TRACKWIDTH = 0.49739;      // m, not measured
constexpr float M = 14.0;                  // kg
constexpr float J = 0.44;                  // kg-m^2, from system identification
constexpr float R_WHEEL = 0.048 / ROOT_2;  // m
constexpr float J_WHEEL = 0.0009;          // kg-m^2
constexpr float C_MOTOR = 2.5e-4 * 0.02299f;          // N-m-s/rad
constexpr float UK_MOTOR = 0.14 * 0.02299f;           // N-m
constexpr float COF_WHEEL = 0.9;

constexpr float GEAR_RATIO = 13.7;
constexpr float P_IDLE = 3;         // W
constexpr float P_FOS = 0.87;

constexpr float KP_V_XY = 1500;
constexpr float KP_V_ROT = 30;

constexpr float KI_V = 0;

constexpr float IV_MAX = 120;

constexpr float KP = 0;
constexpr float KI = 0.5f;
constexpr float BEYBLADE_DELAY = .25;  // s
constexpr float BBterm1 = 10.7717;
constexpr float BBterm2 = -2.0342;
constexpr float BBterm3 = -.5660;
constexpr float BBmax = 10.5;
constexpr float maxTorqueZ = 30;
#endif



constexpr float LATENCY = 0.008;  // s
constexpr float DT = 0.001;       // s

constexpr float K_V = KB;
constexpr float K_VIS = C_MOTOR / KT;
constexpr float K_S = UK_MOTOR / KT;

constexpr float F_MAX = M * 9.81f * COF_WHEEL;    // N, all four wheels together
constexpr float F_MIN_T = 5 / (2 * TRACKWIDTH);  // N per wheel

const float M_EFFECTIVE = M + 2 * J_WHEEL * std::pow(GEAR_RATIO / R_WHEEL, 2.0f);
const float J_EFFECTIVE = J + 4 * J_WHEEL * std::pow((TRACKWIDTH / 2.0f) * (GEAR_RATIO / R_WHEEL), 2.0f);
const Pose2d KP_V{KP_V_XY, KP_V_XY, KP_V_ROT};
const Vector2d MIN_FORCE{-IV_MAX, -IV_MAX}, MAX_FORCE{IV_MAX, IV_MAX};

constexpr int Q_SIZE = (LATENCY / DT);
constexpr int BBQ_SIZE = (BEYBLADE_DELAY / DT);

constexpr float ikr1[3] = {GEAR_RATIO / (R_WHEEL * ROOT_2), GEAR_RATIO / (R_WHEEL * ROOT_2), -(TRACKWIDTH *GEAR_RATIO) / (R_WHEEL * 2)};
constexpr float ikr2[3] = {-GEAR_RATIO / (R_WHEEL * ROOT_2), GEAR_RATIO / (R_WHEEL * ROOT_2), -(TRACKWIDTH *GEAR_RATIO) / (R_WHEEL * 2)};
constexpr float ikr3[3] = {-GEAR_RATIO / (R_WHEEL * ROOT_2), -GEAR_RATIO / (R_WHEEL * ROOT_2), -(TRACKWIDTH *GEAR_RATIO) / (R_WHEEL * 2)};
constexpr float ikr4[3] = {GEAR_RATIO / (R_WHEEL * ROOT_2), -GEAR_RATIO / (R_WHEEL * ROOT_2), -(TRACKWIDTH *GEAR_RATIO) / (R_WHEEL * 2)};

constexpr float fkr1[4] = {R_WHEEL * ROOT_2 / (4 * GEAR_RATIO), -R_WHEEL *ROOT_2 / (4 * GEAR_RATIO), -R_WHEEL *ROOT_2 / (4 * GEAR_RATIO), R_WHEEL *ROOT_2 / (4 * GEAR_RATIO)};
constexpr float fkr2[4] = {R_WHEEL * ROOT_2 / (4 * GEAR_RATIO), R_WHEEL *ROOT_2 / (4 * GEAR_RATIO), -R_WHEEL *ROOT_2 / (4 * GEAR_RATIO), -R_WHEEL *ROOT_2 / (4 * GEAR_RATIO)};
constexpr float fkr3[4] = {-R_WHEEL / (2 * TRACKWIDTH * GEAR_RATIO), -R_WHEEL / (2 * TRACKWIDTH * GEAR_RATIO), -R_WHEEL / (2 * TRACKWIDTH * GEAR_RATIO), -R_WHEEL / (2 * TRACKWIDTH * GEAR_RATIO)};

constexpr float fir1[3] = {ROOT_2 / 4, ROOT_2 / 4, -1 / (TRACKWIDTH * 2)};
constexpr float fir2[3] = {-ROOT_2 / 4, ROOT_2 / 4, -1 / (TRACKWIDTH * 2)};
constexpr float fir3[3] = {-ROOT_2 / 4, -ROOT_2 / 4, -1 / (TRACKWIDTH * 2)};
constexpr float fir4[3] = {ROOT_2 / 4, -ROOT_2 / 4, -1 / (TRACKWIDTH * 2)};

constexpr float ffr1[4] = {1 / ROOT_2, -1 / ROOT_2, -1 / ROOT_2, 1 / ROOT_2};
constexpr float ffr2[4] = {1 / ROOT_2, 1 / ROOT_2, -1 / ROOT_2, -1 / ROOT_2};
constexpr float ffr3[4] = {-TRACKWIDTH / 2, -TRACKWIDTH / 2, -TRACKWIDTH / 2, -TRACKWIDTH / 2};


const float *inverseKinematics[4] = {ikr1, ikr2, ikr3, ikr4};
const float *forwardKinematics[3] = {fkr1, fkr2, fkr3};
const float *forceInverseKinematics[4] = {fir1, fir2, fir3, fir4};
const float *forceKinematics[3] = {ffr1, ffr2, ffr3};

}  // namespace subsystems
