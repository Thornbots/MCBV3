namespace odo{

constexpr float VOLT_MAX = 24;     // V
constexpr float lat = .008;
constexpr float DT = .002;
constexpr int Q_SIZE = lat / DT;

constexpr float C = 0.0025;                                          // N-m-s/rad
constexpr float J = 0.001;// kg-m^2
constexpr float UK = -0.00;                                          // N-m
constexpr float KB = 0.716;                                       // V-s/rad
constexpr float KT = 0.741;                                       // N-m/A
constexpr float RA = 8.705;                                       // ohm
constexpr float RATIO = 1;
constexpr float KP = 50;                                            // sec^-1
constexpr float THETA_DOT_BREAK = 6;                              // rad/s
constexpr float A_DECEL = 0.15 * VOLT_MAX * KT * RATIO / (J * RA);

constexpr float A_SCALE = 0.9;

constexpr float KDT = 0;
constexpr float KDT_REV = 0;

constexpr float KPV = .15; // A-s/rad
constexpr float KIV = 1;                      // A/rad
constexpr float IV_MAX = .1 / KIV;              // rad
constexpr float INT_THRESH = VOLT_MAX * 0.85;  // V
constexpr float TAKEBACK = 0.1;
constexpr float CURRENT_MAX = 5;  // A


constexpr float KSTATIC = (UK * RA) / (KT * RATIO);  // A
constexpr float KV = KB * RATIO;                     // V-s/rad
constexpr float KA = J / (KT * RATIO);               // A-s^2/rad
constexpr float KVISC = C / (KT * RATIO);            // A-s/rad

constexpr float VELO_MAX = VOLT_MAX / (KB * RATIO);  // rad/s

}