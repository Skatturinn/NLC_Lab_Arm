// replay_common.hpp - shared by replay_old.cpp (current shared/ code) and replay_new.cpp (proposal_headers/).
// Loads a record_joints log and injects the same faults for both filters.
#pragma once
#include <array>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <cmath>
#include <chrono>
#include <iostream>
struct Row { double t; std::array<double,6> e; std::array<std::array<double,4>,4> q; std::array<int,4> cal; int pass; bool enc_ok = true; };
enum Slot { ARM = 0, WRIST = 1, BASE = 2, FORE = 3 };

inline std::vector<Row> LoadLog(const std::string& path) {
    std::ifstream in(path); std::string line; std::getline(in, line); std::vector<Row> R;
    while (std::getline(in, line)) {
        std::stringstream ss(line); std::string f; std::vector<double> v;
        while (std::getline(ss, f, ',')) v.push_back(std::stod(f));
        Row r; r.t = v[0]; for (int i = 0; i < 6; i++) r.e[i] = v[1 + i];
        for (int k = 0; k < 4; k++) { for (int i = 0; i < 4; i++) r.q[k][i] = v[7 + 5*k + i]; r.cal[k] = int(v[11 + 5*k]); }
        r.pass = int(v[27]); R.push_back(r);
    }
    return R;
}
inline size_t TareRow(const std::vector<Row>& R) { size_t i = 0; while (i < R.size() && R[i].pass == 0) i++; return i - 100; }
// first row at or after time t where the arm is moving (any joint changes > 0.3 deg over 0.1 s)
inline size_t MovingAt(const std::vector<Row>& R, double t) {
    for (size_t i = 10; i < R.size(); i++) if (R[i].t >= t)
        for (int j = 0; j < 5; j++) if (std::fabs(R[i].e[j] - R[i-10].e[j]) > 0.3) return i;
    return R.size() - 1;
}
inline std::array<double,4> YawWorld(const std::array<double,4>& q, double deg) {  // rotate about the BNO world z: Rz * q
    double h = deg * M_PI / 360.0, c = std::cos(h), s = std::sin(h);
    return {c*q[0] - s*q[3], c*q[1] - s*q[2], c*q[2] + s*q[1], c*q[3] + s*q[0]};
}
struct Faults { size_t zero1, drop0, drop1, enc0, enc1, snap; };
// F1 one zero WRIST packet | F2 WRIST missing 1 s, comes back restarted (gyro calib 0, heading 60 deg off)
// F3 no encoder readings for 1 s | F4 FOREARM heading snaps 170 deg and stays (the BNO fusion snap)
inline Faults InjectFaults(std::vector<Row>& R, int only = 0) {  // only = 1..4 injects just that fault
    Faults f;
    f.zero1 = MovingAt(R, 15.0);
    f.drop0 = MovingAt(R, 30.0); f.drop1 = f.drop0 + 100;
    f.enc0 = MovingAt(R, 45.0);  f.enc1 = f.enc0 + 100;
    f.snap = MovingAt(R, 60.0);
    if (!only || only == 1) { R[f.zero1].q[WRIST] = {0,0,0,0}; R[f.zero1].cal[WRIST] = 0; }
    if (!only || only == 2) {
        for (size_t i = f.drop0; i < f.drop1; i++) { R[i].q[WRIST] = {0,0,0,0}; R[i].cal[WRIST] = 0; }
        for (size_t i = f.drop1; i < R.size(); i++) { R[i].q[WRIST] = YawWorld(R[i].q[WRIST], 60.0); if (i < f.drop1 + 300) R[i].cal[WRIST] &= 0xCF; }
    }
    if (!only || only == 3) for (size_t i = f.enc0; i < f.enc1; i++) R[i].enc_ok = false;
    if (!only || only == 4) for (size_t i = f.snap; i < R.size(); i++) R[i].q[FORE] = YawWorld(R[i].q[FORE], 170.0);
    std::cerr << "faults at t = " << R[f.zero1].t << " (zero), " << R[f.drop0].t << " (dropout+restart), " << R[f.enc0].t << " (encoder outage), " << R[f.snap].t << " (forearm snap)\n";
    return f;
}
