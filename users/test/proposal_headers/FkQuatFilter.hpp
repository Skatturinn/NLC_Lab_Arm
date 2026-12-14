// FkQuatFilter.hpp : joint-state filter that compares each IMU's measured orientation with the orientation
// forward kinematics predicts (EKF or UKF, same model). Used by ArmEstimator.hpp in EKF mode (chosen 2026-12-14).
// State (21): link angles theta1..6, speeds, IMU heading drift psi (arm, fore, wrist), backlash width b2..b4
// (link - encoder = +-b/2 by the encoders' last direction), IMU tilt error c (arm, fore, wrist).
// IMU measurement: q_meas,k = base_aligned^-1 * k_aligned (ImuJoints Aligned with kImuMount).
#pragma once
#include <array>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>
#include "ImuJoints.hpp"
namespace fkq {
using namespace imujoints;
constexpr int N = 21;
using Vx = Eigen::Matrix<double, N, 1>;
using Mx = Eigen::Matrix<double, N, N>;
using M3x = Eigen::Matrix<double, 3, N>;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;

// ---- quaternion helpers (Hamilton, w x y z) ----
inline V3 LogDeg(Quat q) {  // rotation vector [deg] of q
    if (q[0] < 0) q = {-q[0], -q[1], -q[2], -q[3]};
    const double s = std::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (s < 1e-12) return V3(2 * q[1], 2 * q[2], 2 * q[3]) * kRad2Deg;
    const double ang = 2.0 * std::atan2(s, q[0]) * kRad2Deg;
    return V3(q[1], q[2], q[3]) * (ang / s);
}
inline V3 ToV(const Vec3& a) { return V3(a[0], a[1], a[2]); }
inline Quat Link(int k, const double* th) { return k == 0 ? LinkArm(th) : k == 1 ? LinkForearm(th) : LinkWrist(th); }
inline const int kChainLen[3] = {2, 3, 5};  // arm sees J1,J2; forearm J1..J3; wrist J1..J5

// q_pred of IMU k (0 arm, 1 fore, 2 wrist) at the time the packet was taken
inline bool g_tilt = true;   // signed model: IMU tilt error states 18-20 in use  // signed model: IMU tilt error states 18-20 in use
inline Quat Predict(int k, const Vx& x, double age) {
    double th[6];
    for (int j = 0; j < 6; j++) th[j] = x(j) - age * x(6 + j);
    if (g_tilt) th[1] += x(18 + k);
    return Mul(AxisAngle(kZ, x(12 + k)), Link(k, th));
}
// predicted measurement in tangent coordinates around q_meas (actual measurement = 0): z = -Log(q_meas * q_pred^-1)
inline V3 Zpred(int k, const Vx& x, double age, const Quat& qm) { return -LogDeg(Mul(qm, Conj(Predict(k, x, age)))); }

// EKF Jacobian of Zpred: joint axes in the base frame (turned by the heading offset), vertical for psi.
inline M3x Jacobian(int k, const Vx& x, double age) {
    double th[6];
    for (int j = 0; j < 6; j++) th[j] = x(j) - age * x(6 + j);
    if (g_tilt) th[1] += x(18 + k);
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
    if (g_tilt) H.col(18 + k) = H.col(1);
    return H;
}

struct FKFilter {
    enum Mode { EKF, UKF } mode = EKF;
    bool signed_bl = true;             // false: beta random walk (v1); true: direction-signed backlash + IMU tilt
    double q_b = 1e-4, q_c = 1.0;     // [deg^2/s] backlash width (nearly constant), IMU tilt error (slow)
    double v_dir = 1.0;                // [deg/s] the joint is moving in a direction above this speed
    std::array<double, 3> s{0, 0, 0};  // last direction of J2..J4 (0 = not moved yet), from the ENCODERS:
    std::array<double, 3> anchor{};    // it flips once an encoder has moved dir_deg the other way from its last turn
    double dir_deg = 0.3;
    bool anchored = false;
    double alpha = 1.0, beta_ut = 2.0, kappa = 0.0;  // UKF sigma-point parameters
    // noise (same numbers as ArmKF where they exist: s2 = 0.1, imu_share = 0.3 -> r_enc 0.143, r_imu 0.333 deg^2)
    double q_acc = 3e3, r_enc = 0.1 / 0.7, r_enc6 = 0.1, r_imu_tilt = 3.0, r_imu_head = 3.0;  // tuned 2026-12-13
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
        if (signed_bl) for (int i = 15; i < 18; i++) P(i, i) = 4.0;   // backlash width unknown at start (+-2 deg)
        for (int i = 18; i < 21; i++) P(i, i) = signed_bl ? 0.1 : 1e-12; // tilt error: 0 right after the tare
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
        if (signed_bl) {
            for (int i = 15; i < 18; i++) P(i, i) += q_b * dt;
            for (int i = 18; i < 21; i++) P(i, i) += q_c * dt;
        } else {
            for (int i = 15; i < 18; i++) P(i, i) += (q_beta_still + m * (q_beta_move - q_beta_still)) * dt;
        }
    }
    void UpdateEncoders(const double* enc, double age) {  // linear: identical in EKF and UKF
        if (!anchored) { for (int j = 0; j < 3; j++) anchor[j] = enc[j + 1]; anchored = true; }
        for (int j = 0; j < 3; j++) {
            const double d = enc[j + 1] - anchor[j];
            if (s[j] >= 0 && d > 0) anchor[j] = enc[j + 1];            // still going up: follow the peak
            else if (s[j] <= 0 && d < 0) anchor[j] = enc[j + 1];       // still going down
            if (d > dir_deg && s[j] <= 0) { s[j] = 1; anchor[j] = enc[j + 1]; }
            else if (d < -dir_deg && s[j] >= 0) { s[j] = -1; anchor[j] = enc[j + 1]; }
        }
        for (int j = 0; j < 6; j++) {
            Vx h = Vx::Zero();
            h(j) = 1.0;
            h(6 + j) = -age;
            if (j >= 1 && j <= 3) h(14 + j) = signed_bl ? -0.5 * s[j - 1] : -1.0;  // beta2..4 / b2..4 at 15..17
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
    // Gyro joint speeds (ImuJoints::JointRatesFromGyros), each measured `age` s ago. Linear: z = omega_j.
    // Same as ArmKF::UpdateGyroRates (r_gyro, gyro_acc).
    double r_gyro = 0.3, gyro_acc = 1000.0;
    void UpdateGyroRates(const std::array<double, 5>& rate, double age) {
        UpdateGyroRates(rate, {true, true, true, true, true}, age);
    }
    // use[j] false: one of joint j's two IMUs is missing, skip that joint.
    // z_j = omega_j,  R_j = r_gyro + (gyro_acc * age)^2   (the speed may have changed while the reading was in transit)
    void UpdateGyroRates(const std::array<double, 5>& rate, const std::array<bool, 5>& use, double age) {
        for (int j = 0; j < 5; j++) {
            if (!use[j]) continue;
            const Vx Ph = P.col(6 + j);
            const double S = Ph(6 + j) + r_gyro + (gyro_acc * age) * (gyro_acc * age);
            const Vx K = Ph / S;
            x += K * (rate[j] - x(6 + j));
            P -= K * Ph.transpose();
        }
    }
    // After a re-tare: the IMUs were just re-referenced to the encoders, so heading drift psi and tilt error c
    // start again from 0 (with their start uncertainty). Backlash widths b are kept: they belong to the gears.
    void ResetDrift() {
        for (int i : {12, 13, 14, 18, 19, 20}) {
            x(i) = 0.0;
            P.row(i).setZero();
            P.col(i).setZero();
        }
        for (int i = 12; i < 15; i++) P(i, i) = 0.1;
        for (int i = 18; i < 21; i++) P(i, i) = signed_bl ? 0.1 : 1e-12;
    }
    double Motor(int j) const {
        if (j < 1 || j > 3) return x(j);
        return x(j) - (signed_bl ? 0.5 * s[j - 1] * x(14 + j) : x(14 + j));
    }
};

}  // namespace fkq
