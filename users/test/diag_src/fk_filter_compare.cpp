// fk_filter_compare.cpp LOG.csv [LOG.csv ...]
// EKF vs UKF on the same forward-kinematics quaternion model, replayed on logged live runs (gyro_sweep_*.csv),
// with the current ArmKF (IMU joint angles + offsets) as the baseline. Everything except the IMU update is shared.
//
// State (18, all angles in deg / speeds in deg/s):
//   0-5   theta1..6   true LINK angles
//   6-11  omega1..6   joint speeds (constant-speed model)
//   12-14 psi_arm, psi_fore, psi_wrist   heading drift of each IMU (rotation about vertical, vs the base IMU)
//   15-17 beta2, beta3, beta4            "beta" model: link - encoder, random walk (v1)
//                                        "signed" model: backlash WIDTH b2..b4; link - encoder = s_j * b_j / 2,
//                                        s_j = +1 / -1 = direction the joint last moved (flips on reversal)
//   18-20 c_arm, c_fore, c_wrist         "signed" model only: IMU tilt error about the J2-J4 axis (does not flip)
//                                        Rz(psi) * Exp(a2 c) * L(theta) == L(theta with theta2 + c): so c enters the
//                                        FK of that IMU exactly like theta2, and its Jacobian column is a2.
// Measurements:
//   encoder j : z = theta_j - age*omega_j - beta_j (j = 2..4)             linear, identical in both filters
//   IMU k     : q_meas,k = Rz(psi_k) * L_k(theta - age*omega)              the ONLY place EKF and UKF differ
//               q_meas,k = base_aligned^-1 * k_aligned (the tare of RobotInterface, mountings kImuMount)
//               residual r_k = Log(q_meas,k * q_pred,k^-1)  [deg, 3-vector]
// Outage test: encoders unused while fmod(t - t0 + phase, 10 s) < L, L = 1, 3, 5 s, phases 0 and 4 s.
// Score while moving (an encoder changed > 0.3 deg within 0.2 s): motor estimate (theta - beta) vs encoder.
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <chrono>
#include <random>
#include <cmath>
#include <cstdlib>
#include <Eigen/Dense>
#include "ImuJoints.hpp"
#include "ArmKF.hpp"
#include "FkQuatFilter.hpp"
using namespace imujoints;

using namespace fkq;
// ---------------- log ----------------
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

struct Result { std::vector<std::array<double, 5>> err; std::vector<double> still_steps; double imu_s = 0; long upd = 0, rej = 0;
                std::vector<std::array<double, 3>> beta_still; std::vector<std::array<int, 3>> dir_still; std::array<double, 3> psi{}; std::array<double, 6> bc{}; };

// filter: 0 ArmKF, 1 ArmKF + gyro, 2 EKF (signed backlash + IMU tilt), 3 EKF + gyro, 4 UKF + gyro
static Result Run(const std::vector<Row>& R, int filter, double gap_len, double gap_phase, const std::vector<char>& mov) {
    const double lag = 0.031;
    static const double enc_lag = std::getenv("ENCLAG") ? std::atof(std::getenv("ENCLAG")) : 0.0;   // servo staleness [s]
    static const double gyro_lag = std::getenv("GLAG") ? std::atof(std::getenv("GLAG")) : 0.015;
    double shift = 1e18;
    for (auto& r : R) if (r.newpkt) shift = std::min(shift, r.t - r.esp);
    // tare at the first row: aligned quaternion = link rotation from the encoders
    Quat ref[4];
    { const double* e = R[0].e; const Quat link[4] = {LinkArm(e), LinkWrist(e), {1, 0, 0, 0}, LinkForearm(e)};
      for (int k = 0; k < 4; k++) ref[k] = RefForTare(R[0].q[k], kMount[k], link[k]); }
    FKFilter f; ArmKF a;
    auto envd = [](const char* n, double d) { const char* v = std::getenv(n); return v ? std::atof(v) : d; };
    f.q_acc = envd("QACC", f.q_acc); f.q_c = envd("QC", f.q_c); f.q_psi_move = envd("QPSI", f.q_psi_move);
    f.r_imu_tilt = envd("RTILT", f.r_imu_tilt); f.r_imu_head = envd("RHEAD", f.r_imu_head);
    const bool ak = filter <= 1, gyro = filter == 1 || filter >= 3;
    g_tilt = true;
    f.signed_bl = true;
    if (filter == 4) { f.mode = FKFilter::UKF; f.alpha = 1.0; }
    f.Init(R[0].e);
    { std::array<double, 6> e0; for (int j = 0; j < 6; j++) e0[j] = R[0].e[j]; a.InitState(e0); }
    Result res;
    std::ofstream* dump = nullptr; std::ofstream dumpf;
    if (const char* dp = std::getenv("DUMP")) if (filter == std::atoi(std::getenv("DUMP_FILTER") ? std::getenv("DUMP_FILTER") : "2") && gap_len == 0) {
        dumpf.open(dp); dump = &dumpf;
        dumpf << "t,e1,e2,e3,e4,e5,o1,o2,o3,o4,o5,m1,m2,m3,m4,m5,w1,w2,w3,w4,w5,w6,pa,pf,pw,b2,b3,b4,ca,cf,cw,s2,s3,s4,mov\n"; }
    std::array<int, 3> lastdir{0, 0, 0};
    double prev_out[5] = {0};
    for (size_t i = 0; i < R.size(); i++) {
        const Row& r = R[i];
        if (i > 0) { const double dt = r.t - R[i - 1].t; if (ak) a.Predict(dt); else f.Predict(dt); }
        const bool gap = gap_len > 0 && std::fmod(r.t - R[0].t + gap_phase, 10.0) < gap_len;
        if (r.newenc && !gap) {
            if (ak) { std::array<double, 6> e; for (int j = 0; j < 6; j++) e[j] = r.e[j]; a.UpdateEncoders(e, enc_lag); }
            else f.UpdateEncoders(r.e, enc_lag);
        }
        if (r.newpkt) {
            const double age = std::max(0.0, r.t - (r.esp + shift - lag));
            Quat al[4];
            for (int k = 0; k < 4; k++) al[k] = Aligned(r.q[k], ref[k], kMount[k]);
            const double gage = std::max(0.0, r.t - (r.esp + shift - gyro_lag));
            auto rates = [&](const double* th) { return JointRatesFromGyros(th, kMount[2], kMount[0], kMount[3], kMount[1], r.g[2], r.g[0], r.g[3], r.g[1]); };
            if (ak) {
                auto deg = JointsFromImus(al[2], al[0], al[3], al[1]);
                std::array<bool, 5> use{true, true, true, true, true};
                const auto t0 = std::chrono::steady_clock::now();
                auto rej = a.UpdateImuAngles(deg, use, age);
                res.imu_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                res.upd++; for (bool b : rej) res.rej += b;
                if (gyro) { auto fa = a.GetFilteredAngles(); const double th[6] = {fa[0], fa[1], fa[2], fa[3], fa[4], fa[5]};
                            a.UpdateGyroRates(rates(th), use, gage); }
            } else {
                const Quat qb = Conj(al[2]);
                f.UpdateImu(0, Mul(qb, al[0]), age);  // arm
                f.UpdateImu(1, Mul(qb, al[3]), age);  // forearm
                f.UpdateImu(2, Mul(qb, al[1]), age);  // wrist
                if (gyro) { double th[6]; for (int j = 0; j < 6; j++) th[j] = f.x(j); f.UpdateGyroRates(rates(th), gage); }
            }
        }
        double out[5], motor[5];
        if (ak) { auto th = a.GetFilteredAngles(); for (int j = 0; j < 5; j++) out[j] = motor[j] = th[j]; }
        else for (int j = 0; j < 5; j++) { out[j] = f.x(j); motor[j] = f.Motor(j); }
        if (gap && mov[i]) { std::array<double, 5> e; for (int j = 0; j < 5; j++) e[j] = motor[j] - r.e[j]; res.err.push_back(e); }
        if (gap_len == 0 && i > 0 && !mov[i]) for (int j = 0; j < 5; j++) res.still_steps.push_back(out[j] - prev_out[j]);
        for (int j = 0; j < 5; j++) prev_out[j] = out[j];
        if (dump) { *dump << r.t; for (int j = 0; j < 5; j++) *dump << "," << r.e[j]; for (int j = 0; j < 5; j++) *dump << "," << out[j];
                    for (int j = 0; j < 5; j++) *dump << "," << motor[j]; for (int i = 6; i < 21; i++) *dump << "," << f.x(i);
                    *dump << "," << f.s[0] << "," << f.s[1] << "," << f.s[2] << "," << int(mov[i]) << "\n"; }
        if (i >= 20) for (int j = 0; j < 3; j++) { const double d = r.e[j + 1] - R[i - 20].e[j + 1]; if (std::abs(d) > 0.5) lastdir[j] = d > 0 ? 1 : -1; }
        if (gap_len == 0 && !ak && !mov[i]) { res.beta_still.push_back({f.x(1) - f.Motor(1), f.x(2) - f.Motor(2), f.x(3) - f.Motor(3)}); res.dir_still.push_back(lastdir); }
    }
    if (!ak) { res.imu_s = f.imu_time; res.upd = f.imu_updates; res.rej = f.rejected; res.psi = {f.x(12), f.x(13), f.x(14)};
                      res.bc = {f.x(15), f.x(16), f.x(17), f.x(18), f.x(19), f.x(20)}; }
    return res;
}

static void CheckJacobian() {
    std::mt19937 rng(1); std::uniform_real_distribution<double> U(-40, 40), W(-30, 30);
    double worst = 0;
    for (int trial = 0; trial < 200; trial++) {
        Vx x = Vx::Zero();
        for (int j = 0; j < 6; j++) { x(j) = U(rng); x(6 + j) = W(rng); }
        for (int i = 12; i < 18; i++) x(i) = U(rng) / 10;
        const double age = 0.031;
        for (int k = 0; k < 3; k++) {
            // measurement close to the prediction (as in use): q_meas = small rotation * q_pred
            const Quat qm = Mul(AxisAngle({0.6, 0.0, 0.8}, 1.0), Predict(k, x, age));
            const M3x H = Jacobian(k, x, age);
            for (int i = 0; i < N; i++) {
                Vx dx = Vx::Zero(); dx(i) = 1e-4;
                const V3 num = (Zpred(k, x + dx, age, qm) - Zpred(k, x - dx, age, qm)) / 2e-4;
                worst = std::max(worst, (num - H.col(i)).cwiseAbs().maxCoeff());
            }
        }
    }
    std::cout << "Jacobian check (analytic joint axes vs numeric derivative, 200 random poses, 1 deg residual): max diff "
              << worst << " (per deg)\n";
}

static double Rms(const std::vector<double>& v) { double s = 0; for (double d : v) s += d * d; return v.empty() ? NAN : std::sqrt(s / v.size()); }

int main(int argc, char** argv) {
    std::cout << std::fixed << std::setprecision(3);
    g_tilt = true;   // check the full model (tilt columns included)
    CheckJacobian();
    std::vector<std::vector<Row>> logs; std::vector<std::vector<char>> movs;
    for (int a = 1; a < argc; a++) {
        logs.push_back(Load(argv[a]));
        auto& R = logs.back();
        std::vector<double> dts; for (size_t i = 1; i < R.size(); i++) dts.push_back(R[i].t - R[i - 1].t);
        std::nth_element(dts.begin(), dts.begin() + dts.size() / 2, dts.end());
        const int kk = std::max(1, int(std::round(0.2 / dts[dts.size() / 2])));
        std::vector<char> mov(R.size(), 0);
        for (size_t i = kk; i < R.size(); i++) for (int j = 0; j < 5; j++) if (std::abs(R[i].e[j] - R[i - kk].e[j]) > 0.3) mov[i] = 1;
        movs.push_back(mov);
        std::cout << argv[a] << ": " << R.size() << " rows\n";
    }
    const char* names[5] = {"ArmKF, no gyro", "ArmKF + gyro (current)", "EKF, no gyro", "EKF + gyro", "UKF + gyro"};
    for (int filt = 0; filt < 5; filt++) {
        std::cout << "\n" << names[filt] << "\n";
        for (double L : {1.0, 3.0, 5.0}) {
            std::vector<double> all; std::array<std::vector<double>, 5> pj; double worst = 0;
            for (size_t l = 0; l < logs.size(); l++) for (double ph : {0.0, 4.0}) {
                auto r = Run(logs[l], filt, L, ph, movs[l]);
                for (auto& e : r.err) for (int j = 0; j < 5; j++) { all.push_back(e[j]); pj[j].push_back(e[j]); worst = std::max(worst, std::abs(e[j])); }
            }
            std::cout << "  " << L << " s outage: rms " << Rms(all) << "  worst " << worst << "   J1..J5";
            for (int j = 0; j < 5; j++) std::cout << " " << Rms(pj[j]);
            std::cout << "\n";
        }
        std::vector<double> steps; double ts = 0; long up = 0, rej = 0;
        std::array<std::array<double, 2>, 3> bsum{}; std::array<std::array<int, 2>, 3> bn{};
        for (size_t l = 0; l < logs.size(); l++) {
            auto r = Run(logs[l], filt, 0, 0, movs[l]);
            steps.insert(steps.end(), r.still_steps.begin(), r.still_steps.end());
            ts += r.imu_s; up += r.upd; rej += r.rej;
            for (size_t i = 0; i < r.beta_still.size(); i++) for (int j = 0; j < 3; j++)
                if (r.dir_still[i][j] != 0) { int s = r.dir_still[i][j] > 0; bsum[j][s] += r.beta_still[i][j]; bn[j][s]++; }
            if (filt >= 2) std::cout << "  log " << l << " end: psi arm/fore/wrist " << r.psi[0] << " " << r.psi[1] << " " << r.psi[2] << " deg";
            if (filt >= 2) std::cout << " | backlash width b2..b4 " << r.bc[0] << " " << r.bc[1] << " " << r.bc[2]
                                     << " | IMU tilt error c arm/fore/wrist " << r.bc[3] << " " << r.bc[4] << " " << r.bc[5];
            if (filt >= 2) std::cout << "\n";
        }
        std::cout << "  still jitter " << 1000 * Rms(steps) << " mdeg/step | IMU update time " << 1e6 * ts / std::max(1L, up)
                  << " us per packet | rejected " << rej << "\n";
        if (filt >= 2) {
            std::cout << "  link - encoder while held (after moving +  /  after moving -):";
            for (int j = 0; j < 3; j++) std::cout << "  J" << j + 2 << " " << bsum[j][1] / std::max(1, bn[j][1]) << " / " << bsum[j][0] / std::max(1, bn[j][0]);
            std::cout << "\n";
        }
    }
}
