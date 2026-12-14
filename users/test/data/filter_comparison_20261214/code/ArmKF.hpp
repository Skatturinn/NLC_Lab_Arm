// ArmKF.hpp - linear Kalman filter on joint angles (PROPOSAL, users/test). Replaces ArmUKF.
//
// State x = [theta_1..6, omega_1..6, b_1..5]  (deg, deg/s, deg)
//   theta  joint angle            omega  joint speed (MEASURED: it comes only from how the readings change)
//   b_j    IMU offset of joint j: how far the IMU joint angle sits from the true angle (mounting/tare error,
//          slow heading drift). The filter learns it, so the IMU adds its motion, not its error.
//
// Model: constant speed between readings (no command guess). Its uncertainty comes from acceleration: q_acc.
// Readings, each applied for the moment it was TAKEN, `age` seconds before now:
//   encoder j : z = theta_j - age*omega_j          + noise (r_enc)
//   IMU j     : z = theta_j - age*omega_j + b_j    + noise (r_imu), only when a new ESP32 packet arrived
// (theta_j - age*omega_j is where the joint was `age` ago at constant speed.)
// The IMU share w sets r_enc = s2/(1-w), r_imu = s2/w.
#ifndef ARM_KF_HPP
#define ARM_KF_HPP
#include <array>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>

class ArmKF {
public:
    double imu_share = 0.3;   // 0 = encoders only, 1 = IMU only (J1..J5); J6 is always encoder only. 2026-12-10 causal
                              // replay: 0-30 % track best, any share >= 10 % survives a 1 s encoder outage (22 -> 2.2 deg)
    double s2 = 0.1;          // [deg^2] base reading variance; r_enc = s2/(1-w), r_imu = s2/w
    double q_acc = 3e5;       // [deg^2/s^3] acceleration noise of the constant-speed model (tuned offline)
    // How fast an IMU offset may change [deg^2/s]. Floor test 2026-12-12: at rest the offsets do not move
    // (< 0.001 deg/min over 5 min); they jump 0.1-0.6 deg per shake and up to 2 deg (J1) while joints move.
    // So the offset noise depends on motion: q_bias_still at rest, ramping to q_bias_move between
    // v_still and v_move deg/s of the fastest joint (any joint: one joint's shake shifts all IMUs).
    double q_bias_still = 0.1;    // tuned 2026-12-12 (tools/bias_tune.py, simulated 1 s encoder outages on 4 logs)
    double q_bias_move = 10.0;
    double v_still = 0.5;     // [deg/s]
    double v_move = 3.0;      // [deg/s]
    double p_bias0 = 0.1;     // [deg^2] offset uncertainty right after a tare
    double gate_deg = 5.0;    // an IMU reading further than max(gate, 3 sigma) from the prediction is not used

    ArmKF() { x_.setZero(); P_.setZero(); }

    void InitState(const std::array<double, 6>& enc) {
        x_.setZero(); P_.setZero();
        for (int i = 0; i < 6; i++) { x_(i) = enc[i]; P_(i, i) = 0.1; P_(6 + i, 6 + i) = 10.0; }
        for (int j = 0; j < 5; j++) P_(12 + j, 12 + j) = p_bias0;
    }

    // Move the state forward by dt seconds at constant speed.
    void Predict(double dt) {
        if (dt <= 0.0) return;
        for (int i = 0; i < 6; i++) x_(i) += dt * x_(6 + i);
        Eigen::Matrix<double, N, N> F = Eigen::Matrix<double, N, N>::Identity();
        for (int i = 0; i < 6; i++) F(i, 6 + i) = dt;
        P_ = F * P_ * F.transpose();
        for (int i = 0; i < 6; i++) {
            P_(i, i)         += q_acc * dt * dt * dt * dt / 4.0;
            P_(i, 6 + i)     += q_acc * dt * dt * dt / 2.0;
            P_(6 + i, i)     += q_acc * dt * dt * dt / 2.0;
            P_(6 + i, 6 + i) += q_acc * dt * dt;
        }
        const double qb = BiasNoise();
        for (int j = 0; j < 5; j++) P_(12 + j, 12 + j) += qb * dt;
    }

    // Encoder angles read `age` seconds ago.
    void UpdateEncoders(const std::array<double, 6>& enc, double age) {
        const double r = (imu_share >= 1.0) ? -1.0 : s2 / (1.0 - imu_share);
        for (int j = 0; j < 6; j++) {
            const double r_j = (j == 5) ? s2 : r;    // J6 has no IMU: always use its encoder
            if (r_j < 0.0) continue;
            Update(j, age, false, enc[j], r_j);
        }
    }

    // IMU joint angles of a packet taken `age` seconds ago. use[j] = false: one of joint j's IMUs is missing.
    // Returns which joints were rejected by the gate (the caller raises the flag; nothing is re-tared).
    std::array<bool, 5> UpdateImuAngles(const std::array<double, 5>& imu_deg, const std::array<bool, 5>& use, double age) {
        std::array<bool, 5> rejected{};
        if (imu_share <= 0.0) return rejected;
        const double r = s2 / imu_share;
        const bool with_offset = imu_share < 1.0;    // IMU only: nothing to learn the offset against
        for (int j = 0; j < 5; j++) {
            if (!use[j]) continue;
            if (!Update(j, age, with_offset, imu_deg[j], r, true)) rejected[j] = true;
        }
        return rejected;
    }

    // Joint speeds from the IMU gyros [deg/s] (link angular rates turned into joint rates with the current angles),
    // measured `age` s ago. z = omega_j + noise(r_gyro). Constant-speed model: the speed `age` ago is omega_j,
    // with q_acc*age of extra uncertainty. (EXPERIMENT 2026-12-13, not used by RobotInterface yet.)
    double r_gyro = 0.3;      // [(deg/s)^2] gyro joint-speed noise (at rest: 0.3-0.7 deg/s std)
    double gyro_acc = 1000.0; // [deg/s^2] (replay best on 3 logs) typical joint acceleration: the speed may have changed by gyro_acc*age
                              // since the reading was taken. (q_acc*age would be ~95 deg/s here: gyro ignored.)
    void UpdateGyroRates(const std::array<double, 5>& rate_dps, const std::array<bool, 5>& use, double age) {
        for (int j = 0; j < 5; j++) {
            if (!use[j]) continue;
            Eigen::Matrix<double, N, 1> h = Eigen::Matrix<double, N, 1>::Zero();
            h(6 + j) = 1.0;
            const double innov = rate_dps[j] - x_(6 + j);
            const Eigen::Matrix<double, N, 1> Ph = P_ * h;
            const double S = h.dot(Ph) + r_gyro + (gyro_acc * age) * (gyro_acc * age);
            const Eigen::Matrix<double, N, 1> K = Ph / S;
            x_ += K * innov;
            P_ -= K * Ph.transpose();
        }
    }

    // After a new IMU tare the learned offsets no longer apply: forget them.
    void ResetImuOffsets() {
        x_.tail<5>().setZero();
        P_.bottomRows<5>().setZero(); P_.rightCols<5>().setZero();
        P_.bottomRightCorner<5, 5>() = Eigen::Matrix<double, 5, 5>::Identity() * p_bias0;
    }

    std::array<double, 5> GetImuOffsets() const { std::array<double, 5> b; for (int i = 0; i < 5; i++) b[i] = x_(12 + i); return b; }
    std::array<double, 6> GetFilteredAngles() const { std::array<double, 6> a; for (int i = 0; i < 6; i++) a[i] = x_(i); return a; }
    std::array<double, 6> GetFilteredVelocities() const { std::array<double, 6> v; for (int i = 0; i < 6; i++) v[i] = x_(i + 6); return v; }

    // Offset noise for the current motion: q_bias_still .. q_bias_move, linear in the fastest joint speed.
    double BiasNoise() const {
        double v = 0.0;
        for (int i = 0; i < 6; i++) v = std::max(v, std::fabs(x_(6 + i)));
        const double a = std::min(1.0, std::max(0.0, (v - v_still) / std::max(1e-9, v_move - v_still)));
        return q_bias_still + a * (q_bias_move - q_bias_still);
    }

private:
    static constexpr int N = 17;
    Eigen::Matrix<double, N, 1> x_;
    Eigen::Matrix<double, N, N> P_;

    // One reading of joint j: z = theta_j - age*omega_j (+ b_j if with_offset) + noise(R).
    // H has at most three non-zero entries. Angles wrap at 360. Returns false if gated out.
    bool Update(int j, double age, bool with_offset, double z, double R, bool gate = false) {
        Eigen::Matrix<double, N, 1> h = Eigen::Matrix<double, N, 1>::Zero();
        h(j) = 1.0; h(6 + j) = -age;
        if (with_offset) h(12 + j) = 1.0;
        const double pred = h.dot(x_);
        const double innov = std::remainder(z - pred, 360.0);
        const Eigen::Matrix<double, N, 1> Ph = P_ * h;
        // A reading `age` old is compared through theta - age*omega; at constant speed that is exact, but the
        // speed may have changed during `age`, which adds q_acc*age^3/3 of uncertainty.
        const double S = h.dot(Ph) + R + q_acc * age * age * age / 3.0;
        if (gate && std::fabs(innov) > std::max(gate_deg, 3.0 * std::sqrt(S))) return false;
        const Eigen::Matrix<double, N, 1> K = Ph / S;
        x_ += K * innov;
        P_ -= K * Ph.transpose();
        return true;
    }
};
#endif
