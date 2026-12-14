// replay_v2.cpp LOG.csv OUT.csv : the new ArmKF (proposal_headers) on a logged live run, fed the way the
// RobotInterface loop feeds it: 10 ms steps, encoders with age 0 on their rows, each IMU packet once with
// age = now - (ESP32 time + smallest offset - 30 ms).
#include <fstream>
#include <sstream>
#include <vector>
#include <map>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include "ArmKF.hpp"
int main(int argc, char** argv) {
    std::ifstream in(argv[1]); std::string line; std::getline(in, line);
    std::vector<std::string> hdr; { std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) hdr.push_back(f); }
    auto col = [&](const std::string& n) { return int(std::find(hdr.begin(), hdr.end(), n) - hdr.begin()); };
    struct R { double t; int ph; double e[6], m[5], esp; };
    std::vector<R> rows;
    while (std::getline(in, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) v.push_back(std::stod(f));
        R r; r.t = v[0]; r.ph = int(v[1]);
        for (int j = 0; j < 6; j++) r.e[j] = v[col("enc" + std::to_string(j + 1))];
        for (int j = 0; j < 5; j++) r.m[j] = v[col("imu" + std::to_string(j + 1))];
        r.esp = v[col("esp_ms")] / 1000.0;
        if ((r.ph == 1 || r.ph == 2 || r.ph == 3 || r.ph == 99) && r.esp > 0) rows.push_back(r);
    }
    // encoder rows: same 5-row phase pick as the Python
    int best = 0, bc = -1;
    for (int o = 0; o < 5; o++) { int c = 0; for (size_t i = o + 1; i < rows.size(); i += 5) for (int j = 0; j < 6; j++) if (rows[i].e[j] != rows[i-1].e[j]) { c++; break; } if (c > bc) { bc = c; best = o; } }
    double shift = 1e18; for (size_t i = 0; i < rows.size(); i++) if (i == 0 || rows[i].esp != rows[i-1].esp) shift = std::min(shift, rows[i].t - rows[i].esp);
    ArmKF f;
    if (argc > 3) f.imu_share = std::stod(argv[3]);
    if (argc > 4) f.q_acc = std::stod(argv[4]);
    const double lag = argc > 5 ? std::stod(argv[5]) / 1000.0 : 0.030;
    const double gap0 = argc > 6 ? std::stod(argv[6]) : -1, gap1 = argc > 7 ? std::stod(argv[7]) : -1;
    std::array<double, 6> e0; for (int j = 0; j < 6; j++) e0[j] = rows[0].e[j]; f.InitState(e0);
    std::ofstream out(argv[2]); out << "t,kf1,kf2,kf3,kf4,kf5,vel1,vel2,vel3,vel4,vel5,ie1,ie2,ie3,ie4,ie5,ii1,ii2,ii3,ii4,ii5\n";
    for (size_t i = 0; i < rows.size(); i++) {
        if (i > 0) f.Predict(rows[i].t - rows[i-1].t);
        double ie[5], ii[5]; for (int j = 0; j < 5; j++) ie[j] = ii[j] = std::nan("");
        const bool in_gap = rows[i].t >= gap0 && rows[i].t < gap1;
        if (i >= 1 && (i - 1) % 5 == size_t(best)) {   // prediction error of this encoder reading, then use it
            auto a = f.GetFilteredAngles(); for (int j = 0; j < 5; j++) ie[j] = rows[i].e[j] - a[j];
            if (!in_gap) { std::array<double, 6> e; for (int j = 0; j < 6; j++) e[j] = rows[i].e[j]; f.UpdateEncoders(e, 0.0); }
        }
        if (i == 0 || rows[i].esp != rows[i-1].esp) {
            std::array<double, 5> m; for (int j = 0; j < 5; j++) m[j] = rows[i].m[j];
            double age = std::max(0.0, rows[i].t - (rows[i].esp + shift - lag));
            auto a = f.GetFilteredAngles(); auto v = f.GetFilteredVelocities(); auto b = f.GetImuOffsets();
            for (int j = 0; j < 5; j++) ii[j] = m[j] - (a[j] - age * v[j] + (f.imu_share < 1.0 ? b[j] : 0.0));
            f.UpdateImuAngles(m, {true, true, true, true, true}, age);
        }
        auto a = f.GetFilteredAngles(); auto v = f.GetFilteredVelocities();
        out << std::fixed << std::setprecision(4) << rows[i].t; for (int j = 0; j < 5; j++) out << "," << a[j]; for (int j = 0; j < 5; j++) out << "," << v[j];
        for (int j = 0; j < 5; j++) out << "," << ie[j]; for (int j = 0; j < 5; j++) out << "," << ii[j]; out << "\n";
    }
}
