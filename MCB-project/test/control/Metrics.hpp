// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>
#include "GimbalLoop.hpp"

// Standard scenarios and the numbers taken from them. Degrees and milliseconds.
namespace control_sim {

inline std::vector<double> slice(const std::vector<double>& x, std::size_t from, std::size_t to) {
    return {x.begin() + from, x.begin() + std::min(to, x.size())};
}
inline double mean(const std::vector<double>& x) {
    double sum = 0;
    for (double v : x) sum += v;
    return sum / x.size();
}

// RMS between two frequencies after a linear detrend, as measured from POSE.
inline double bandRms(const std::vector<double>& x, double lowHz, double highHz, double* peakHz = nullptr) {
    std::vector<double> d;
    for (std::size_t i = 0; i < x.size(); i += 10) d.push_back(x[i]);  // 100 Hz
    const double n = d.size();
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (std::size_t i = 0; i < d.size(); ++i) {
        sx += i; sy += d[i]; sxx += static_cast<double>(i) * i; sxy += i * d[i];
    }
    const double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx), offset = (sy - slope * sx) / n;
    double window = 0;
    for (std::size_t i = 0; i < d.size(); ++i) {
        const double w = 0.5 - 0.5 * std::cos(2 * kPi * i / n);
        window += w * w;
        d[i] = (d[i] - offset - slope * i) * w;
    }
    double total = 0, best = 0;
    for (int k = std::ceil(lowHz * n / 100); k <= highHz * n / 100; ++k) {
        std::complex<double> z = 0;
        for (std::size_t i = 0; i < d.size(); ++i) z += d[i] * std::polar(1.0, -2 * kPi * k * i / n);
        const double power = 2 * std::norm(z) / window / n;
        total += power;
        if (power > best) {
            best = power;
            if (peakHz) *peakHz = k * 100 / n;
        }
    }
    return std::sqrt(total);
}

struct Shake {
    double pose = 0, posePeakHz = 0, pitch = 0, yaw = 0, yawPeakHz = 0;  // 5-15 Hz RMS
};
// Idle patrol: level aim, yaw turning at PATROL_SPEED. The robot's measured case.
inline Shake patrolShake(const PlantParams& p, const LoopConfig& c, double yawRate = -0.2) {
    const Trace t = run(p, c, 9, [=](double s) {
        Drive d;
        d.yaw = yawRate * s;
        d.yawRate = yawRate;
        return d;
    });
    Shake out;
    out.pose = bandRms(slice(t.posePitch, 4000, 9000), 5, 15, &out.posePeakHz);
    out.pitch = bandRms(slice(t.pitch, 4000, 9000), 5, 15);
    out.yaw = bandRms(slice(t.yaw, 4000, 9000), 5, 15, &out.yawPeakHz);
    return out;
}

// Yaw 5-15 Hz RMS in the last 2 s after a 90 deg slew: a kick that starts any limit
// cycle the play can sustain while the target holds still.
inline double kickShake(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 5, [](double s) { Drive d; d.yaw = s < 1 ? 0 : -kPi / 2; return d; });
    return bandRms(slice(t.yaw, 3000, 5000), 5, 15);
}

// Setpoint steps of 0.3 rad in yaw and 0.1 rad in pitch. `parked` is the error left at
// the end: against the true yaw, but for pitch against POSE, since play hides the rest.
struct Step { double overshoot = 0, settleMs = 0, parked = 0; };  // deg; to within `band` of the end
inline Step stepResponse(const std::vector<double>& x, std::size_t at, double band, double target) {
    const double end = mean(slice(x, x.size() - 400, x.size()));
    Step out;
    std::size_t last = at;
    for (std::size_t i = at; i < x.size(); ++i) {
        out.overshoot = std::max(out.overshoot, x[i] - end);
        if (std::abs(x[i] - end) > band) last = i;
    }
    out.settleMs = static_cast<double>(last - at);
    out.parked = std::abs(end - target);
    return out;
}
inline Step yawStep(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 4, [](double s) { Drive d; d.yaw = s < 1 ? 0 : 0.3; return d; });
    return stepResponse(t.yaw, 1000, 1.5, 0.3 / kDeg);
}
inline Step pitchStep(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 5, [](double s) { Drive d; d.pitch = s < 2.5 ? 0.05 : 0.15; return d; });
    return stepResponse(t.posePitch, 2500, 0.5, 0.15 / kDeg);
}

inline double peakFrom(const std::vector<double>& x, std::size_t at) {
    const double ref = mean(slice(x, at - 500, at));
    double peak = 0;
    for (std::size_t i = at; i < x.size(); ++i) peak = std::max(peak, std::abs(x[i] - ref));
    return peak;
}
// World-pitch error while braking tips the chassis and turret 4 deg over 0.3 s, then
// back the other way. The moment is scaled per plant so every one tips 4 deg.
inline double brakingError(const PlantParams& p, const LoopConfig& c) {
    const auto brake = [](double moment, bool both) {
        return [=](double s) {
            Drive d;
            const auto pulse = [&](double at) {
                return s > at && s < at + 0.3 ? 0.5 - 0.5 * std::cos(2 * kPi * (s - at) / 0.3) : 0.0;
            };
            d.baseMoment = moment * (pulse(4) - (both ? pulse(5) : 0.0));
            return d;
        };
    };
    LoopConfig jointHold = c;
    jointHold.holdsWorld = false;
    const double tilt = peakFrom(slice(run(p, jointHold, 5, brake(1, false)).turret, 0, 5000), 4000);
    return peakFrom(run(p, c, 6.5, brake(4 / tilt, true)).pitch, 4000);
}
// RMS error following a target weaving at 1 Hz in pitch and 0.8 Hz in yaw.
struct Tracking { double pitch = 0, yaw = 0; };
inline Tracking tracking(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 7, [](double s) {
        Drive d;
        const double wp = 2 * kPi, wy = 2 * kPi * 0.8;
        d.pitch = 0.08 + 0.06 * std::sin(wp * s); d.pitchRate = 0.06 * wp * std::cos(wp * s);
        d.yaw = 0.3 * std::sin(wy * s); d.yawRate = 0.3 * wy * std::cos(wy * s);
        return d;
    });
    const auto rms = [](std::vector<double> x) {
        const double m = mean(x);
        double sum = 0;
        for (double v : x) sum += (v - m) * (v - m);
        return std::sqrt(sum / x.size());
    };
    return {rms(slice(t.pitchError, 4000, 7000)), rms(slice(t.yawError, 4500, 7000))};
}
// World-pitch error 0.3-1 s after turning the head 90 deg back and forth: a tilt
// estimate that mistakes the turn for tilt moves the barrel here in chicken mode.
inline double turnError(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 9, [](double s) { Drive d; d.yaw = s < 2 || s >= 7 ? 0 : kPi / 2; return d; });
    const double before = mean(slice(t.pitch, 6500, 7000));
    double sum = 0;
    for (int i = 7300; i < 8000; ++i) sum += std::abs(t.pitch[i] - before);
    return sum / 700;
}
// Sawtooth spin (SawtoothSpin.hpp): 4.5 to 9 rad/s over 2 s, reset at the chassis
// loop's 25 rad/s^2.
struct Spin { double yawPeak = 0, yawShake = 0; };
inline Spin sawtoothSpin(const PlantParams& p, const LoopConfig& c) {
    double rate = 0;
    const Trace t = run(p, c, 8, [&rate](double s) {
        const double command = s < 1 ? 0 : -(4.5 + 2.25 * std::fmod(s, 2.0));
        rate += std::clamp(command - rate, -0.025, 0.025);
        Drive d;
        d.chassisRate = rate;
        return d;
    });
    Spin out;
    for (std::size_t i = 2500; i < t.size(); ++i) out.yawPeak = std::max(out.yawPeak, std::abs(t.yawError[i]));
    out.yawShake = bandRms(slice(t.yaw, 4000, 8000), 5, 15);
    return out;
}
// Ten shots at 10 Hz: 3.2 g at 22 m/s, 5 ms in the barrel, on a 35 mm pitch lever
// (CAD centre-of-mass height) and a 10 mm yaw lever (assumed; the axis is centred).
struct Recoil { double pitch = 0, yaw = 0; };
inline Recoil recoil(const PlantParams& p, const LoopConfig& c) {
    const Trace t = run(p, c, 5, [](double s) {
        Drive d;
        if (s > 4 && std::fmod(s, 0.1) < 0.005) {
            const double force = 0.0032 * 22 / 0.005;
            d.recoil = -force * 0.035;
            d.yawRecoil = force * 0.010;
        }
        return d;
    });
    return {peakFrom(t.pitch, 4000), peakFrom(t.yaw, 4000)};
}

// Loop gain seen at the motor command, from a small sine added there: L = -c/(c+d).
struct Margins { double gainDb = 99, phaseDeg = 180, sensitivity = 0, crossoverHz = 0; };
inline Margins margins(PlantParams p, LoopConfig c, bool pitchAxis) {
    p.linear = true;
    c.pitch.kstatic = 0;  // a relay has no margin; the time-domain runs keep it
    Margins m;
    std::complex<double> last = 0;
    double lastHz = 0;
    for (double hz = 1; hz < 60; hz *= 1.06) {
        const double cycles = std::ceil(1.0 * hz), seconds = 3 + cycles / hz;
        const double amplitude = pitchAxis ? 300 : 400;  // counts
        const Trace t = run(p, c, seconds, [&](double s) {
            Drive d;
            (pitchAxis ? d.pitchInject : d.yawInject) = amplitude * std::sin(2 * kPi * hz * s);
            return d;
        });
        const auto& x = pitchAxis ? t.pitchCommand : t.yawCommand;
        const double offset = mean(slice(x, 3000, x.size()));
        std::complex<double> z = 0, in = 0;
        for (std::size_t i = 3000; i < x.size(); ++i) {
            const auto e = std::polar(1.0, -2 * kPi * hz * i * kTick);
            z += (x[i] - offset) * e;
            in += amplitude * std::sin(2 * kPi * hz * i * kTick) * e;
        }
        const std::complex<double> loop = -z / (z + in);
        m.sensitivity = std::max(m.sensitivity, std::abs(1.0 / (1.0 + loop)));
        if (lastHz > 0) {
            if (std::abs(last) >= 1 && std::abs(loop) < 1) {
                m.phaseDeg = std::min(m.phaseDeg, std::abs(std::arg(-loop)) / kDeg);
                m.crossoverHz = hz;
            }
            if (last.imag() * loop.imag() < 0 && loop.real() < 0 && std::abs(loop) < 1)
                m.gainDb = std::min(m.gainDb, -20 * std::log10(std::abs(loop)));
        }
        last = loop;
        lastHz = hz;
    }
    return m;
}
}  // namespace control_sim
