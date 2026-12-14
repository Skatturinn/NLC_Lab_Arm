// fk_filter_compare.cpp LOG.csv [LOG.csv ...]
// EKF vs UKF on the same forward-kinematics quaternion model, replayed on logged live runs (gyro_sweep_*.csv),
// with the current ArmKF (IMU joint angles + offsets) as the baseline. Everything except the IMU update is shared.
//
// State (18, all angles in deg / speeds in deg/s):
//   0-5   theta1..6   true LINK angles
//   6-11  omega1..6   joint speeds (constant-speed model)
//   12-14 psi_arm, psi_fore, psi_wrist   heading drift of each IMU (rotation about vertical, vs the base IMU)
//   15-17 beta2, beta3, beta4            link - encoder (backlash / bending) for J2..J4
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
#include <Eigen/Dense>
#include "ImuJoints.hpp"
#include "ArmKF.hpp"
using namespace imujoints;

constexpr int N = 18;
using Vx = Eigen::Matrix<double, N, 1>;
using Mx = Eigen::Matrix<double, N, N>;
using M3x = Eigen::Matrix<double, 3, N>;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;

// ---- quaternion helpers (Hamilton, w x y z) ----
static V3 LogDeg(Quat q) {  // rotation vector [deg] of q
    if (q[0] < 0) q = {-q[0], -q[1], -q[2], -q[3]};
    const double s = std::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (s < 1e-12) return V3(2 * q[1], 2 * q[2], 2 * q[3]) * kRad2Deg;
    const double ang = 2.0 * std::atan2(s, q[0]) * kRad2Deg;
    return V3(q[1], q[2], q[3]) * (ang / s);
}
static V3 ToV(const Vec3& a) { return V3(a[0], a[1], a[2]); }
static Quat Link(int k, const double* th) { return k == 0 ? LinkArm(th) : k == 1 ? LinkForearm(th) : LinkWrist(th); }
static const int kChainLen[3] = {2, 3, 5};  // arm sees J1,J2; forearm J1..J3; wrist J1..J5

// q_pred of IMU k (0 arm, 1 fore, 2 wrist) at the time the packet was taken
static Quat Predict(int k, const Vx& x, double age) {
    double th[6];
    for (int j = 0; j < 6; j++) th[j] = x(j) - age * x(6 + j);
    return Mul(AxisAngle(kZ, x(12 + k)), Link(k, th));
}
// predicted measurement in tangent coordinates around q_meas (actual measurement = 0): z = -Log(q_meas * q_pred^-1)
static V3 Zpred(int k, const Vx& x, double age, const Quat& qm) { return -LogDeg(Mul(qm, Conj(Predict(k, x, age)))); }

// EKF Jacobian of Zpred: joint axes in the base frame (turned by the heading offset), vertical for psi.
static M3x Jacobian(int k, const Vx& x, double age) {
    double th[6];
    for (int j = 0; j < 6; j++) th[j] = x(j) - age * x(6 + j);
    const Quat rz = AxisAngle(kZ, x(12 + k));
    Vec3 a[5];
    a[0] = kZ;
    a[1] = Rotate(AxisAngle(kZ, th[0]), kMinusY);
    a[2] = a[1];
    a[3] = a[1];
    a[4] = Rotate(Mul(LinkForearm(th), AxisAngle(kMinusY, th[3])), kZ);
    M3x H = M3x::Zero();
    for (int j = 0; j < kChainLen[k]; j++) {
        const V3 aw = ToV(Rotate(rz, a[j]));
        H.col(j) = aw;
        H.col(6 + j) = -age * aw;
    }
    H.col(12 + k) = V3(0, 0, 1);
    return H;
}

struct FKFilter {
    enum Mode { EKF, UKF } mode = EKF;
    double alpha = 1.0, beta_ut = 2.0, kappa = 0.0;  // UKF sigma-point parameters
    // noise (same numbers as ArmKF where they exist: s2 = 0.1, imu_share = 0.3 -> r_enc 0.143, r_imu 0.333 deg^2)
    double q_acc = 3e5, r_enc = 0.1 / 0.7, r_enc6 = 0.1, r_imu_tilt = 0.1 / 0.3, r_imu_head = 0.1 / 0.3;
    double q_psi_still = 0.01, q_psi_move = 0.5;      // [deg^2/s]  heading drift random walk
    double q_beta_still = 0.01, q_beta_move = 10.0;   // [deg^2/s]  backlash: moves when the joint moves
    double v_still = 0.5, v_move = 3.0, gate_deg = 5.0;
    Vx x = Vx::Zero();
    Mx P = Mx::Zero();
    double imu_time = 0.0;
    long imu_updates = 0, rejected = 0;

    void Init(const double* enc) {
        x.setZero();
        for (int j = 0; j < 6; j++) x(j) = enc[j];
        P.setZero();
        for (int j = 0; j < 6; j++) { P(j, j) = 0.1; P(6 + j, 6 + j) = 1.0; }
        for (int i = 12; i < 18; i++) P(i, i) = 0.1;
    }
    double Moving() const {
        double v = 0;
        for (int j = 0; j < 5; j++) v = std::max(v, std::abs(x(6 + j)));
        return std::min(1.0, std::max(0.0, (v - v_still) / (v_move - v_still)));
    }
    void Predict(double dt) {
        if (dt <= 0) return;
        const double m = Moving();
        Mx F = Mx::Identity();
        for (int j = 0; j < 6; j++) F(j, 6 + j) = dt;
        x = F * x;
        P = F * P * F.transpose();
        for (int j = 0; j < 6; j++) {
            P(j, j) += q_acc * dt * dt * dt / 3;
            P(j, 6 + j) += q_acc * dt * dt / 2;
            P(6 + j, j) += q_acc * dt * dt / 2;
            P(6 + j, 6 + j) += q_acc * dt;
        }
        for (int i = 12; i < 15; i++) P(i, i) += (q_psi_still + m * (q_psi_move - q_psi_still)) * dt;
        for (int i = 15; i < 18; i++) P(i, i) += (q_beta_still + m * (q_beta_move - q_beta_still)) * dt;
    }
    void UpdateEncoders(const double* enc, double age) {  // linear: identical in EKF and UKF
        for (int j = 0; j < 6; j++) {
            Vx h = Vx::Zero();
            h(j) = 1.0;
            h(6 + j) = -age;
            if (j >= 1 && j <= 3) h(14 + j) = -1.0;  // beta2..4 at 15..17
            const double y = enc[j] - h.dot(x);
            const Vx Ph = P * h;
            const double S = h.dot(Ph) + (j == 5 ? r_enc6 : r_enc);
            const Vx K = Ph / S;
            x += K * y;
            P -= K * Ph.transpose();
        }
    }
    M3 Rimu() const { return V3(r_imu_tilt, r_imu_tilt, r_imu_head).asDiagonal(); }
    bool Gate(const V3& y, const M3& S) {
        double sig = std::sqrt(S.diagonal().maxCoeff());
        if (y.cwiseAbs().maxCoeff() > std::max(gate_deg, 3 * sig)) { rejected++; return false; }
        return true;
    }
    bool UpdateImu(int k, const Quat& qm, double age) {
        const auto t0 = std::chrono::steady_clock::now();
        bool ok = mode == EKF ? UpdateImuEKF(k, qm, age) : UpdateImuUKF(k, qm, age);
        imu_time += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        imu_updates++;
        return ok;
    }
    bool UpdateImuEKF(int k, const Quat& qm, double age) {
        const V3 y = -Zpred(k, x, age, qm);            // innovation = 0 - z_pred = Log(q_meas q_pred^-1)
        const M3x H = Jacobian(k, x, age);
        const Eigen::Matrix<double, N, 3> PHt = P * H.transpose();
        const M3 S = H * PHt + Rimu();
        if (!Gate(y, S)) return false;
        const Eigen::Matrix<double, N, 3> K = PHt * S.inverse();
        x += K * y;
        P -= K * PHt.transpose();
        P = 0.5 * (P + P.transpose());
        return true;
    }
    bool UpdateImuUKF(int k, const Quat& qm, double age) {
        const double lambda = alpha * alpha * (N + kappa) - N;
        const double c = N + lambda;
        const double wm0 = lambda / c, wc0 = wm0 + (1 - alpha * alpha + beta_ut), wi = 0.5 / c;
        Eigen::LLT<Mx> llt(c * P);
        Mx L = llt.matrixL();
        if (llt.info() != Eigen::Success) L = Eigen::LLT<Mx>(c * P + 1e-9 * Mx::Identity()).matrixL();
        std::array<Vx, 2 * N + 1> X;
        std::array<V3, 2 * N + 1> Z;
        X[0] = x;
        for (int i = 0; i < N; i++) { X[1 + i] = x + L.col(i); X[1 + N + i] = x - L.col(i); }
        V3 zbar = V3::Zero();
        for (int i = 0; i < 2 * N + 1; i++) { Z[i] = Zpred(k, X[i], age, qm); zbar += (i == 0 ? wm0 : wi) * Z[i]; }
        M3 S = Rimu();
        Eigen::Matrix<double, N, 3> Pxz = Eigen::Matrix<double, N, 3>::Zero();
        for (int i = 0; i < 2 * N + 1; i++) {
            const double w = i == 0 ? wc0 : wi;
            const V3 dz = Z[i] - zbar;
            S += w * dz * dz.transpose();
            Pxz += w * (X[i] - x) * dz.transpose();
        }
        const V3 y = -zbar;
        if (!Gate(y, S)) return false;
        const Eigen::Matrix<double, N, 3> K = Pxz * S.inverse();
        x += K * y;
        P -= K * S * K.transpose();
        P = 0.5 * (P + P.transpose());
        return true;
    }
    double Motor(int j) const { return x(j) - ((j >= 1 && j <= 3) ? x(14 + j) : 0.0); }
};

// ---------------- log ----------------
struct Row { double t, esp, et; int newpkt, newenc; double e[6]; Quat q[4]; };  // q: arm, wrist, base, fore (raw)
static const Quat kMount[4] = {{0.0233, 0.9997, 0.0082, -0.0084}, {0.0115, 0.0267, -0.7168, -0.6967},
                               {0.5, 0.5, -0.5, -0.5}, {0.5193, 0.4853, -0.4868, 0.5078}};

static std::vector<Row> Load(const std::string& path) {
    std::ifstream in(path); std::string line; std::getline(in, line);
    std::vector<std::string> hdr; { std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) hdr.push_back(f); }
    auto col = [&](const std::string& n) { auto it = std::find(hdr.begin(), hdr.end(), n); if (it == hdr.end()) { std::cerr << "no column " << n << "\n"; exit(1); } return int(it - hdr.begin()); };
    const char* names[4] = {"arm", "wrist", "base", "fore"};
    std::vector<Row> rows;
    while (std::getline(in, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string f;
        while (std::getline(ss, f, ',')) v.push_back(f.empty() ? 0.0 : std::stod(f));
        if (v.size() < hdr.size()) continue;
        if (v[col("phase")] < 1 || v[col("esp_ms")] <= 0) continue;
        Row r; r.t = v[col("t_ms")] / 1000; r.esp = v[col("esp_ms")] / 1000; r.et = v[col("enc_t_ms")];
        for (int j = 0; j < 6; j++) r.e[j] = v[col("enc" + std::to_string(j + 1))];
        for (int k = 0; k < 4; k++) for (int c = 0; c < 4; c++) r.q[k][c] = v[col(std::string("raw_") + names[k] + "_" + "wxyz"[c])];
        rows.push_back(r);
    }
    for (size_t i = 0; i < rows.size(); i++) {
        rows[i].newpkt = i == 0 || rows[i].esp != rows[i - 1].esp;
        rows[i].newenc = i == 0 || rows[i].et != rows[i - 1].et;
    }
    return rows;
}

struct Result { std::vector<std::array<double, 5>> err; std::vector<double> still_steps; double imu_s = 0; long upd = 0, rej = 0;
                std::vector<std::array<double, 3>> beta_still; std::vector<std::array<int, 3>> dir_still; std::array<double, 3> psi{}; };

// filter: 0 ArmKF, 1 EKF, 2 UKF(alpha 1), 3 UKF(alpha 0.5)
static Result Run(const std::vector<Row>& R, int filter, double gap_len, double gap_phase, const std::vector<char>& mov) {
    const double lag = 0.031;
    double shift = 1e18;
    for (auto& r : R) if (r.newpkt) shift = std::min(shift, r.t - r.esp);
    // tare at the first row: aligned quaternion = link rotation from the encoders
    Quat ref[4];
    { const double* e = R[0].e; const Quat link[4] = {LinkArm(e), LinkWrist(e), {1, 0, 0, 0}, LinkForearm(e)};
      for (int k = 0; k < 4; k++) ref[k] = RefForTare(R[0].q[k], kMount[k], link[k]); }
    FKFilter f; ArmKF a;
    if (filter >= 2) { f.mode = FKFilter::UKF; f.alpha = filter == 2 ? 1.0 : 0.5; }
    f.Init(R[0].e);
    { std::array<double, 6> e0; for (int j = 0; j < 6; j++) e0[j] = R[0].e[j]; a.InitState(e0); }
    Result res;
    std::array<int, 3> lastdir{0, 0, 0};
    double prev_out[5] = {0};
    for (size_t i = 0; i < R.size(); i++) {
        const Row& r = R[i];
        if (i > 0) { const double dt = r.t - R[i - 1].t; if (filter == 0) a.Predict(dt); else f.Predict(dt); }
        const bool gap = gap_len > 0 && std::fmod(r.t - R[0].t + gap_phase, 10.0) < gap_len;
        if (r.newenc && !gap) {
            if (filter == 0) { std::array<double, 6> e; for (int j = 0; j < 6; j++) e[j] = r.e[j]; a.UpdateEncoders(e, 0.0); }
            else f.UpdateEncoders(r.e, 0.0);
        }
        if (r.newpkt) {
            const double age = std::max(0.0, r.t - (r.esp + shift - lag));
            Quat al[4];
            for (int k = 0; k < 4; k++) al[k] = Aligned(r.q[k], ref[k], kMount[k]);
            if (filter == 0) {
                auto deg = JointsFromImus(al[2], al[0], al[3], al[1]);
                std::array<bool, 5> use{true, true, true, true, true};
                const auto t0 = std::chrono::steady_clock::now();
                auto rej = a.UpdateImuAngles(deg, use, age);
                res.imu_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                res.upd++; for (bool b : rej) res.rej += b;
            } else {
                const Quat qb = Conj(al[2]);
                f.UpdateImu(0, Mul(qb, al[0]), age);  // arm
                f.UpdateImu(1, Mul(qb, al[3]), age);  // forearm
                f.UpdateImu(2, Mul(qb, al[1]), age);  // wrist
            }
        }
        double out[5], motor[5];
        if (filter == 0) { auto th = a.GetFilteredAngles(); for (int j = 0; j < 5; j++) out[j] = motor[j] = th[j]; }
        else for (int j = 0; j < 5; j++) { out[j] = f.x(j); motor[j] = f.Motor(j); }
        if (gap && mov[i]) { std::array<double, 5> e; for (int j = 0; j < 5; j++) e[j] = motor[j] - r.e[j]; res.err.push_back(e); }
        if (gap_len == 0 && i > 0 && !mov[i]) for (int j = 0; j < 5; j++) res.still_steps.push_back(out[j] - prev_out[j]);
        for (int j = 0; j < 5; j++) prev_out[j] = out[j];
        if (i >= 20) for (int j = 0; j < 3; j++) { const double d = r.e[j + 1] - R[i - 20].e[j + 1]; if (std::abs(d) > 0.5) lastdir[j] = d > 0 ? 1 : -1; }
        if (gap_len == 0 && filter > 0 && !mov[i]) { res.beta_still.push_back({f.x(15), f.x(16), f.x(17)}); res.dir_still.push_back(lastdir); }
    }
    if (filter > 0) { res.imu_s = f.imu_time; res.upd = f.imu_updates; res.rej = f.rejected; res.psi = {f.x(12), f.x(13), f.x(14)}; }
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
    const char* names[4] = {"ArmKF (current)", "EKF  (FK quat)", "UKF  a=1.0", "UKF  a=0.5"};
    for (int filt = 0; filt < 4; filt++) {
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
            if (filt > 0) std::cout << "  log " << l << " end: psi arm/fore/wrist " << r.psi[0] << " " << r.psi[1] << " " << r.psi[2] << " deg\n";
        }
        std::cout << "  still jitter " << 1000 * Rms(steps) << " mdeg/step | IMU update time " << 1e6 * ts / std::max(1L, up)
                  << " us per packet | rejected " << rej << "\n";
        if (filt > 0) {
            std::cout << "  backlash beta while held (after moving +  /  after moving -):";
            for (int j = 0; j < 3; j++) std::cout << "  J" << j + 2 << " " << bsum[j][1] / std::max(1, bn[j][1]) << " / " << bsum[j][0] / std::max(1, bn[j][0]);
            std::cout << "\n";
        }
    }
}
