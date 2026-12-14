// replay_bias.cpp LOG.csv OUT.csv share q_acc lag_ms q_bias_still q_bias_move v_still v_move [gap_period gap_len gap_phase]
// Optional after the gap args: use_gyro gyro_lag_ms r_gyro  (needs gr1..gr5 columns: gyro joint speeds [deg/s])
// Optional simulated encoder outages: encoders unused while fmod(t - t0 + gap_phase, gap_period) < gap_len (s).
// The proposal ArmKF on a logged live run (rows with phase >= 1 and an ESP32 packet), fed like the
// RobotInterface loop: steps between log rows, each new encoder reading with age 0, each new IMU packet once
// with age = now - (ESP32 time + smallest offset - lag). Encoder readings are detected by enc_t_ms changing
// when the log has it, else by the 5-row phase pick used in replay_v2. Writes the filter angles, speeds,
// IMU offsets and the prediction error of each IMU packet.
#include <fstream>
#include <sstream>
#include <vector>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include "ArmKF.hpp"
int main(int argc, char** argv) {
    if (argc < 10) { std::cerr << "usage: LOG OUT share q_acc lag_ms q_still q_move v_still v_move\n"; return 1; }
    std::ifstream in(argv[1]); std::string line; std::getline(in, line);
    std::vector<std::string> hdr; { std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) hdr.push_back(f); }
    auto col = [&](const std::string& n) { auto it = std::find(hdr.begin(), hdr.end(), n); return it == hdr.end() ? -1 : int(it - hdr.begin()); };
    const int ct = col("t") >= 0 ? col("t") : col("t_ms"); const double tscale = col("t") >= 0 ? 1.0 : 0.001;
    const int cet = col("enc_t_ms");
    struct R { double t; int ph; double e[6], m[5], esp, et, gr[5]; };
    const bool has_gr = col("gr1") >= 0;
    std::vector<R> rows;
    while (std::getline(in, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) v.push_back(std::stod(f));
        if ((int)v.size() < (int)hdr.size()) continue;
        R r; r.t = v[ct] * tscale; r.ph = int(v[col("phase")]);
        for (int j = 0; j < 6; j++) r.e[j] = v[col("enc" + std::to_string(j + 1))];
        for (int j = 0; j < 5; j++) r.m[j] = v[col("imu" + std::to_string(j + 1))];
        r.esp = v[col("esp_ms")] / 1000.0; r.et = cet >= 0 ? v[cet] : 0.0;
        for (int j = 0; j < 5; j++) r.gr[j] = has_gr ? v[col("gr" + std::to_string(j + 1))] : 0.0;
        if (r.ph >= 1 && r.esp > 0) rows.push_back(r);
    }
    int best = 0, bc = -1;
    if (cet < 0) for (int o = 0; o < 5; o++) { int c = 0; for (size_t i = o + 1; i < rows.size(); i += 5) for (int j = 0; j < 6; j++) if (rows[i].e[j] != rows[i-1].e[j]) { c++; break; } if (c > bc) { bc = c; best = o; } }
    double shift = 1e18; for (size_t i = 0; i < rows.size(); i++) if (i == 0 || rows[i].esp != rows[i-1].esp) shift = std::min(shift, rows[i].t - rows[i].esp);
    ArmKF f;
    f.imu_share = std::stod(argv[3]); f.q_acc = std::stod(argv[4]);
    const double lag = std::stod(argv[5]) / 1000.0;
    f.q_bias_still = std::stod(argv[6]); f.q_bias_move = std::stod(argv[7]);
    f.v_still = std::stod(argv[8]); f.v_move = std::stod(argv[9]);
    const double gp = argc > 10 ? std::stod(argv[10]) : 0.0, gl = argc > 11 ? std::stod(argv[11]) : 0.0, gph = argc > 12 ? std::stod(argv[12]) : 0.0;
    const bool use_gyro = argc > 13 && std::stoi(argv[13]) != 0 && has_gr;
    const double glag = argc > 14 ? std::stod(argv[14]) / 1000.0 : 0.025;
    if (argc > 15) f.r_gyro = std::stod(argv[15]);
    if (argc > 16) f.gyro_acc = std::stod(argv[16]);
    std::array<double, 6> e0; for (int j = 0; j < 6; j++) e0[j] = rows[0].e[j]; f.InitState(e0);
    std::ofstream out(argv[2]);
    out << "t,ph,gap,kf1,kf2,kf3,kf4,kf5,vel1,vel2,vel3,vel4,vel5,b1,b2,b3,b4,b5,ii1,ii2,ii3,ii4,ii5\n";
    for (size_t i = 0; i < rows.size(); i++) {
        if (i > 0) f.Predict(rows[i].t - rows[i-1].t);
        const bool enc_new = cet >= 0 ? (i == 0 || rows[i].et != rows[i-1].et) : (i >= 1 && (i - 1) % 5 == size_t(best));
        const bool out_gap = gp > 0 && std::fmod(rows[i].t - rows[0].t + gph, gp) < gl;
        if (enc_new && !out_gap) { std::array<double, 6> e; for (int j = 0; j < 6; j++) e[j] = rows[i].e[j]; f.UpdateEncoders(e, 0.0); }
        double ii[5]; for (int j = 0; j < 5; j++) ii[j] = std::nan("");
        if (i == 0 || rows[i].esp != rows[i-1].esp) {
            std::array<double, 5> m; for (int j = 0; j < 5; j++) m[j] = rows[i].m[j];
            const double age = std::max(0.0, rows[i].t - (rows[i].esp + shift - lag));
            auto a = f.GetFilteredAngles(); auto v = f.GetFilteredVelocities(); auto b = f.GetImuOffsets();
            for (int j = 0; j < 5; j++) ii[j] = m[j] - (a[j] - age * v[j] + b[j]);
            if (f.imu_share > 0.0) f.UpdateImuAngles(m, {true, true, true, true, true}, age);
            if (use_gyro) {
                std::array<double, 5> g; for (int j = 0; j < 5; j++) g[j] = rows[i].gr[j];
                f.UpdateGyroRates(g, {true, true, true, true, true}, std::max(0.0, rows[i].t - (rows[i].esp + shift - glag)));
            }
        }
        auto a = f.GetFilteredAngles(); auto v = f.GetFilteredVelocities(); auto b = f.GetImuOffsets();
        out << std::fixed << std::setprecision(5) << rows[i].t << "," << rows[i].ph << "," << (gp > 0 && std::fmod(rows[i].t - rows[0].t + gph, gp) < gl);
        for (int j = 0; j < 5; j++) out << "," << a[j];
        for (int j = 0; j < 5; j++) out << "," << v[j];
        for (int j = 0; j < 5; j++) out << "," << b[j];
        for (int j = 0; j < 5; j++) out << "," << ii[j];
        out << "\n";
    }
}
