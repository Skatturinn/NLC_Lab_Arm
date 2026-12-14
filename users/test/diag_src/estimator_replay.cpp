// estimator_replay.cpp : runs ArmEstimator::Step (the exact code of the RobotInterface thread) on logged runs and
// checks it against the tested filter (FKFilter EKF + gyro, driven as in fk_filter_compare.cpp filter 3).
// Usage: build/estimator_replay logs/gyro_sweep_*.csv
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "ArmEstimator.hpp"
using namespace imujoints;
using fkq::FKFilter;
struct Row { double t, esp, et; int newpkt, newenc; double e[6]; Quat q[4]; Vec3 g[4]; };  // q: arm, wrist, base, fore (raw)
static const Quat kMount[4] = {{0.0233, 0.9997, 0.0082, -0.0084}, {0.0115, 0.0267, -0.7168, -0.6967},
                               {0.5, 0.5, -0.5, -0.5}, {0.5193, 0.4853, -0.4868, 0.5078}};

static std::vector<Row> Load(const std::string& path) {
    std::ifstream in(path); std::string line; std::getline(in, line);
    std::vector<std::string> hdr; { std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) hdr.push_back(f); }
    auto col = [&](const std::string& n) { auto it = std::find(hdr.begin(), hdr.end(), n); if (it == hdr.end()) { std::cerr << "no column " << n << "\n"; exit(1); } return int(it - hdr.begin()); };
    const char* names[4] = {"arm", "wrist", "base", "fore"};
    auto has = [&](const std::string& n) { return std::find(hdr.begin(), hdr.end(), n) != hdr.end(); };
    const bool hasenc = has("enc_t_ms");
    std::vector<Row> rows;
    while (std::getline(in, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string f;
        while (std::getline(ss, f, ',')) v.push_back(f.empty() ? 0.0 : std::stod(f));
        if (v.size() < hdr.size()) continue;
        if ((has("phase") && v[col("phase")] < 1) || v[col("esp_ms")] <= 0) continue;
        Row r; r.t = has("t_ms") ? v[col("t_ms")] / 1000 : v[col("t_s")]; r.esp = v[col("esp_ms")] / 1000;
        r.et = has("enc_t_ms") ? v[col("enc_t_ms")] : 0.0;
        for (int j = 0; j < 6; j++) r.e[j] = v[col("enc" + std::to_string(j + 1))];
        for (int k = 0; k < 4; k++) for (int c = 0; c < 4; c++) r.q[k][c] = v[col(std::string("raw_") + names[k] + "_" + "wxyz"[c])];
        for (int k = 0; k < 4; k++) for (int c = 0; c < 3; c++) {
            const std::string n = std::string("gyro_") + names[k] + "_" + "xyz"[c];
            r.g[k][c] = has(n) ? v[col(n)] : 0.0; }
        rows.push_back(r);
    }
    for (size_t i = 0; i < rows.size(); i++) {
        rows[i].newpkt = i == 0 || rows[i].esp != rows[i - 1].esp;
        bool ch = false;
        if (i > 0 && !hasenc) for (int j = 0; j < 6; j++) ch |= rows[i].e[j] != rows[i - 1].e[j];
        rows[i].newenc = i == 0 || (hasenc ? rows[i].et != rows[i - 1].et : ch);  // demo logs: encoder values changed
    }
    return rows;
}


int main(int argc, char** argv) {
    double worst = 0;
    for (int a = 1; a < argc; a++) {
        const auto R = Load(argv[a]);
        double shift = 1e18;
        for (auto& r : R) if (r.newpkt) shift = std::min(shift, r.t - r.esp);
        Quat ref[4];
        { const double* e = R[0].e; const Quat link[4] = {LinkArm(e), LinkWrist(e), {1, 0, 0, 0}, LinkForearm(e)};
          for (int k = 0; k < 4; k++) ref[k] = RefForTare(R[0].q[k], kMount[k], link[k]); }
        for (double gap_len : {0.0, 1.0, 3.0, 5.0}) {
            // the estimator (RobotInterface code)
            ArmEstimator est; est.SetMount(kMount);
            std::array<Quat, 4> refa; for (int k = 0; k < 4; k++) refa[k] = ref[k];
            est.SetReferences(refa);
            // the tested filter
            FKFilter f; fkq::g_tilt = true; f.signed_bl = true; f.Init(R[0].e);
            double diff = 0, se = 0; long n = 0;
            for (size_t i = 0; i < R.size(); i++) {
                const auto& r = R[i];
                const double dt = i > 0 ? r.t - R[i - 1].t : 0.0;
                const bool gap = gap_len > 0 && std::fmod(r.t - R[0].t, 10.0) < gap_len && i > 0;
                mycobot::Angles enc; for (int j = 0; j < 6; j++) enc[j] = r.e[j];
                ArmEstimator::Packet pk; pk.esp_ms = uint32_t(r.esp * 1000); pk.taken = r.esp + shift;
                for (int k = 0; k < 4; k++) { pk.raw[k] = r.q[k]; pk.gyro[k] = r.g[k]; }
                const auto& o = est.Step(r.t, dt, (r.newenc && !gap) ? &enc : nullptr, 0.0, r.newpkt ? &pk : nullptr);
                // reference: fk_filter_compare filter 3
                if (i > 0) f.Predict(dt);
                if (r.newenc && !gap) f.UpdateEncoders(r.e, 0.0);
                if (r.newpkt) {
                    const double age = std::max(0.0, r.t - (r.esp + shift - 0.031)), gage = std::max(0.0, r.t - (r.esp + shift - 0.015));
                    Quat al[4]; for (int k = 0; k < 4; k++) al[k] = Aligned(r.q[k], ref[k], kMount[k]);
                    const Quat qb = Conj(al[2]);
                    f.UpdateImu(0, Mul(qb, al[0]), age); f.UpdateImu(1, Mul(qb, al[3]), age); f.UpdateImu(2, Mul(qb, al[1]), age);
                    double th[6]; for (int j = 0; j < 6; j++) th[j] = f.x(j);
                    f.UpdateGyroRates(JointRatesFromGyros(th, kMount[2], kMount[0], kMount[3], kMount[1], r.g[2], r.g[0], r.g[3], r.g[1]), gage);
                }
                for (int j = 0; j < 6; j++) diff = std::max({diff, std::abs(o.link_deg[j] - f.x(j)), std::abs(o.motor_deg[j] - f.Motor(j))});
                if (gap) for (int j = 0; j < 5; j++) { const double e = o.motor_deg[j] - r.e[j]; se += e * e; n++; }
            }
            worst = std::max(worst, diff);
            std::cout << argv[a] << "  outage " << gap_len << " s: max |estimator - tested filter| = " << diff << " deg";
            if (n) std::cout << ",  estimator outage RMSE (all times in outage) " << std::sqrt(se / n) << " deg";
            std::cout << "\n";
        }
    }
    // With the encoders running: how well does the filter predict the NEXT encoder reading (50 ms ahead)?
    // prediction = motor angle just before the reading arrives; error = reading - prediction, while moving.
    std::cout << "\nNext-encoder prediction while moving (encoders on), RMSE per joint J1..J5 [deg]:\n";
    for (int a = 1; a < argc; a++) {
        if (std::string(argv[a]).find("raw") != std::string::npos) continue;  // NDOF-era log (magnetometer snaps)
        const auto R = Load(argv[a]);
        double shift = 1e18;
        for (auto& r : R) if (r.newpkt) shift = std::min(shift, r.t - r.esp);
        std::array<Quat, 4> refa;
        { const double* e = R[0].e; const Quat link[4] = {LinkArm(e), LinkWrist(e), {1, 0, 0, 0}, LinkForearm(e)};
          for (int k = 0; k < 4; k++) refa[k] = RefForTare(R[0].q[k], kMount[k], link[k]); }
        for (int gy = 0; gy < 2; gy++) {
            ArmEstimator est; est.SetMount(kMount); est.SetReferences(refa); est.use_gyro = gy;
            double se[5] = {0}; long n = 0; mycobot::Angles prev{}; bool have = false;
            for (size_t i = 0; i < R.size(); i++) {
                const auto& r = R[i];
                const double dt = i > 0 ? r.t - R[i - 1].t : 0.0;
                mycobot::Angles enc; for (int j = 0; j < 6; j++) enc[j] = r.e[j];
                ArmEstimator::Packet pk; pk.esp_ms = uint32_t(r.esp * 1000); pk.taken = r.esp + shift;
                for (int k = 0; k < 4; k++) { pk.raw[k] = r.q[k]; pk.gyro[k] = r.g[k]; }
                if (r.newenc && have && i > 0) {
                    // predict to now with only the time step (no new data yet): motor + speed*dt
                    const auto& o0 = est.Step(r.t, dt, nullptr, 0.0, nullptr);
                    bool moving = false; for (int j = 0; j < 5; j++) moving |= std::abs(enc[j] - prev[j]) > 0.15;  // > 3 deg/s
                    if (moving) { for (int j = 0; j < 5; j++) { const double e = enc[j] - o0.motor_deg[j]; se[j] += e * e; } n++; }
                    est.Step(r.t, 0.0, &enc, 0.0, r.newpkt ? &pk : nullptr);
                } else est.Step(r.t, dt, r.newenc ? &enc : nullptr, 0.0, r.newpkt ? &pk : nullptr);
                if (r.newenc) { prev = enc; have = true; }
            }
            std::cout << "  " << argv[a] << (gy ? "  EKF + gyro:  " : "  EKF no gyro: ");
            double tot = 0; for (int j = 0; j < 5; j++) { std::cout << std::sqrt(se[j] / n) << "  "; tot += se[j]; }
            std::cout << "| all " << std::sqrt(tot / (5.0 * n)) << "  (" << n << " readings)\n";
        }
    }
    std::cout << (worst < 1e-9 ? "PASS" : "FAIL") << ": estimator matches the tested EKF + gyro (max diff " << worst << " deg)\n";
    return worst < 1e-9 ? 0 : 1;
}
