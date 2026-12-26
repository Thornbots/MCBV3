// Copyright 2026 Thornbots. SPDX-License-Identifier: GPL-3.0-or-later
// Control sim command line (README.md#control-sim): `report` prints the standard
// numbers for each tuning; `fit SEED YAW PITCH` searches for plants that match the robot.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "test/control/Configs.hpp"
#include "test/control/FittedPlants.hpp"
#include "test/control/Metrics.hpp"
#include "test/control/RobotData.hpp"

using namespace control_sim;

namespace {
void parallel(std::size_t count, const std::function<void(std::size_t)>& job) {
    const char* setting = std::getenv("CONTROL_SIM_THREADS");
    const int threads = setting ? std::atoi(setting) : 2;
    std::atomic<std::size_t> next{0};
    std::vector<std::thread> pool;
    for (int i = 0; i < std::max(threads, 1); ++i)
        pool.emplace_back([&] { for (std::size_t n; (n = next++) < count;) job(n); });
    for (auto& t : pool) t.join();
}

class Random {
public:
    Random(uint64_t seed, uint64_t index) : state(seed * 0x9e3779b97f4a7c15ULL ^ (index + 1) * 0xbf58476d1ce4e5b9ULL) {}
    double uniform(double a, double b) {
        uint64_t z = state += 0x9e3779b97f4a7c15ULL;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return a + (b - a) * static_cast<double>((z ^ (z >> 31)) >> 11) / 9007199254740992.0;
    }
    double log(double a, double b) { return a * std::exp(uniform(0, std::log(b / a))); }

private:
    uint64_t state;
};

void printRow(const Row& row) {
    std::printf("    {");
    for (std::size_t i = 0; i < row.size(); ++i) std::printf("%s%g", i ? ", " : "", row[i]);
    std::printf("},\n");
    std::fflush(stdout);
}

int fit(uint64_t seed, std::size_t yawTries, std::size_t pitchTries) {
    std::mutex lock;
    std::vector<Row> yaws;
    parallel(yawTries, [&](std::size_t n) {
        Random r(seed, n);
        Row w = nominalRow();
        w[0] = r.uniform(0.02, 0.09); w[1] = r.uniform(0.5, 0.92); w[2] = r.log(0.005, 0.05);
        w[3] = r.log(15, 1500); w[4] = r.log(0.02, 2); w[5] = r.uniform(0, 3);
        w[6] = r.uniform(0, 0.6); w[7] = r.uniform(0.5, 4); w[8] = std::floor(r.uniform(0, 8));
        w[9] = r.uniform(40, 116);
        if (!matchesYaw(w)) return;
        const std::lock_guard<std::mutex> hold(lock);
        yaws.push_back(w);
    });
    std::sort(yaws.begin(), yaws.end());  // independent of thread order
    std::fprintf(stderr, "yaw: %zu of %zu match\n", yaws.size(), yawTries);
    if (yaws.empty()) return 1;
    std::atomic<std::size_t> kept{0};
    parallel(pitchTries, [&](std::size_t n) {
        Random r(seed + 1000003, n);
        Row w = yaws[static_cast<std::size_t>(r.uniform(0, yaws.size()))];
        w[10] = r.log(0.005, 0.03); w[11] = r.log(0.0005, 0.008); w[12] = r.log(15, 600);
        w[13] = r.log(0.03, 1); w[14] = r.uniform(0, 2); w[15] = r.uniform(0, 1);
        w[16] = r.uniform(0.5, 6); w[17] = r.uniform(0.8, 1.02); w[18] = r.uniform(-0.2, 1.4);
        w[19] = (r.uniform(0, 1) < 0.25 ? 1 : -1) * r.uniform(0.003, 0.015);
        w[20] = r.log(0.03, 0.25); w[21] = r.log(5, 25); w[22] = r.log(0.02, 0.2);
        w[23] = r.uniform(-0.02, 0.02); w[24] = r.uniform(-0.11, 0); w[25] = r.uniform(2, 5);
        if (!matchesPitch(w)) return;
        ++kept;
        const std::lock_guard<std::mutex> hold(lock);
        printRow(w);
    });
    std::fprintf(stderr, "pitch: %zu of %zu match\n", kept.load(), pitchTries);
    return 0;
}

std::vector<Row> readRows(const char* path) {
    std::vector<Row> rows;
    if (!path) {
        for (const auto& r : kFitted) rows.push_back(r);
        return rows;
    }
    std::ifstream in(path);
    for (std::string line; std::getline(in, line);) {
        Row row{};
        const char* at = std::strchr(line.c_str(), '{');
        if (!at) continue;
        ++at;
        std::size_t i = 0;
        for (char* end = nullptr; i < row.size(); ++i, at = end + (*end == ',')) row[i] = std::strtod(at, &end);
        rows.push_back(row);
    }
    return rows;
}

void column(const char* name, std::vector<double> x, bool lowIsWorse) {
    std::sort(x.begin(), x.end());
    if (lowIsWorse) std::reverse(x.begin(), x.end());
    std::printf("  %-30s %7.2f %7.2f %7.2f\n", name, x[x.size() / 2], x[x.size() * 9 / 10], x.back());
}

int report(const char* path) {
    std::vector<PlantParams> plants;
    for (const Row& r : readRows(path))
        for (bool light : {false, true}) plants.push_back(plantFrom(r, light));
    std::printf("%zu plants (loaded and light hopper); median, p90, worst\n", plants.size());
    for (const auto& [name, config] : reportConfigs()) {
        const char* const names[] = {"POSE pitch shake deg", "world pitch shake deg", "yaw shake deg",
            "yaw shake after a slew deg", "4 deg braking error deg", "pitch error after a turn deg",
            "pitch tracking RMS deg", "yaw tracking RMS deg", "pitch settle ms", "pitch parked error deg",
            "yaw settle ms", "yaw parked error deg", "spin yaw peak deg", "spin yaw shake deg",
            "recoil pitch deg", "recoil yaw deg", "pitch phase margin deg", "pitch gain margin dB",
            "yaw phase margin deg", "yaw gain margin dB"};
        constexpr int kColumns = std::size(names), kMargins = 4;  // margins are worst when low
        std::vector<std::vector<double>> v(kColumns, std::vector<double>(plants.size()));
        parallel(plants.size(), [&, &c = config](std::size_t i) {
            const auto& p = plants[i];
            const Shake s = patrolShake(p, c);
            const Step ps = pitchStep(p, c), ys = yawStep(p, c);
            const Tracking t = tracking(p, c);
            const Spin w = sawtoothSpin(p, c);
            const Recoil r = recoil(p, c);
            const Margins mp = margins(p, c, true), my = margins(p, c, false);
            const double row[kColumns] = {s.pose, s.pitch, s.yaw, kickShake(p, c), brakingError(p, c),
                turnError(p, c), t.pitch, t.yaw, ps.settleMs, ps.parked, ys.settleMs, ys.parked,
                w.yawPeak, w.yawShake, r.pitch, r.yaw, mp.phaseDeg, mp.gainDb, my.phaseDeg, my.gainDb};
            for (int k = 0; k < kColumns; ++k) v[k][i] = row[k];
        });
        std::printf("%s\n", name.c_str());
        for (int k = 0; k < kColumns; ++k) column(names[k], v[k], k >= kColumns - kMargins);
    }
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc == 5 && !std::strcmp(argv[1], "fit"))
        return fit(std::strtoull(argv[2], nullptr, 10), std::strtoull(argv[3], nullptr, 10),
                   std::strtoull(argv[4], nullptr, 10));
    if (argc >= 2 && !std::strcmp(argv[1], "report")) return report(argc > 2 ? argv[2] : nullptr);
    std::fprintf(stderr, "usage: control_sim report [ROWS] | fit SEED YAW_TRIES PITCH_TRIES\n");
    return 2;
}
