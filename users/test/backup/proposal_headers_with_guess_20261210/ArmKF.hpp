// ArmKF.hpp - linear Kalman filter on joint angles (PROPOSAL, users/test). Replaces ArmUKF.
// State x = [theta_1..6, omega_1..6, b_1..5] (deg, deg/s, deg). b_j = IMU offset on joint j: the encoders are
// ground truth, so the filter learns how far each IMU joint angle sits from them and uses the IMU's motion,
// not its offset. theta/omega Predict() is ArmUKF::Predict unchanged; b drifts slowly (q_bias).
// Both sensors measure joint angles directly (encoders J1..J6, IMUs J1..J5 via ImuJoints.hpp), so each
// measurement picks one entry of the state (H = row j of the identity) and the plain Kalman update is
// exact: no sigma points, no forward kinematics inside the filter.
#ifndef ARM_KF_HPP
#define ARM_KF_HPP
#include <array>
#include <cmath>
#include <Eigen/Dense>

class ArmKF {
public:
    double r_enc = 0.01;   // encoder measurement variance [deg^2] (same as the old UKF: encoders = ground truth)
    double r_imu = 0.15;   // IMU joint-angle variance [deg^2], measured with the arm still 2026-12-10 (std 0.13-0.38 deg)
    double gate_deg = 5.0; // an IMU angle further than this from the estimate is not used (wrong, not noise)
    double p_bias0 = 0.1;  // offset uncertainty right after a tare [deg^2]
    double q_bias = 1e-3;  // IMU offset drift per 10 ms step [deg^2] (best of 1e-5..1e-2 on the 2026-12-10 log); 0 = off

    ArmKF() { x_.setZero(); P_ = Eigen::Matrix<double, N, N>::Identity() * 0.1; }

    void InitState(const std::array<double, 6>& enc) {
        for (int i = 0; i < 6; i++) { x_(i) = enc[i]; x_(i + 6) = 0.0; }
        x_.tail<5>().setZero();
    }

    void Predict(double dt, const Eigen::Matrix<double, 6, 1>& u_cmd) {  // theta/omega unchanged from ArmUKF
        Eigen::Matrix<double, N, N> F = Eigen::Matrix<double, N, N>::Identity();
        for (int i = 0; i < 6; i++) F(i, i + 6) = dt;
        for (int i = 0; i < 6; i++) x_(i + 6) = (0.2 * x_(i + 6)) + (0.8 * u_cmd(i));
        x_ = F * x_;
        Eigen::Matrix<double, N, N> Q = Eigen::Matrix<double, N, N>::Zero();
        Q.diagonal().head<12>().setConstant(0.05);
        Q.diagonal().tail<5>().setConstant(q_bias);
        P_ = F * P_ * F.transpose() + Q;
        if (q_bias == 0.0) { P_.bottomRows<5>().setZero(); P_.rightCols<5>().setZero(); x_.tail<5>().setZero(); }
    }

    void UpdateEncoders(const std::array<double, 6>& enc) {
        for (int j = 0; j < 6; j++) UpdateAngle(j, enc[j], r_enc);
    }

    // use[j] = false skips joint j (one of its two IMUs is missing: no new reading).
    // Innovation gate: a reading more than gate_deg (or 3 sigma, whichever is larger) from what the filter
    // expects is a wrong measurement (heading snap, restarted IMU), not noise, and is not used.
    // Returns which joints were rejected this step; the caller raises the flag, nothing is re-tared.
    std::array<bool, 5> UpdateImuAngles(const std::array<double, 5>& imu_deg, const std::array<bool, 5>& use) {
        std::array<bool, 5> rejected{};
        for (int j = 0; j < 5; j++) {
            if (!use[j]) continue;
            const double pred = x_(j) + x_(12 + j);                     // IMU reads joint angle + its offset
            const double innov = std::remainder(imu_deg[j] - pred, 360.0);  // shortest way round
            const double S = P_(j, j) + 2.0 * P_(j, 12 + j) + P_(12 + j, 12 + j) + r_imu;
            if (std::fabs(innov) > std::max(gate_deg, 3.0 * std::sqrt(S))) { rejected[j] = true; continue; }
            Update2(j, 12 + j, pred + innov, r_imu);
        }
        return rejected;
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

private:
    static constexpr int N = 17;
    Eigen::Matrix<double, N, 1> x_;
    Eigen::Matrix<double, N, N> P_;

    // Kalman update for one measured angle z of joint j (H = row j of the identity):
    // S = P_jj + R,  K = P(:,j) / S,  x += K (z - x_j),  P -= K P(j,:)
    void UpdateAngle(int j, double z, double R) {
        const double S = P_(j, j) + R;
        const Eigen::Matrix<double, N, 1> K = P_.col(j) / S;
        x_ += K * (z - x_(j));
        P_ -= K * P_.row(j).eval();
    }
    // Same for a measurement of x_a + x_b (H has a 1 at a and at b): an IMU angle = joint angle + IMU offset.
    void Update2(int a, int b, double z, double R) {
        if (P_(b, b) == 0.0) { UpdateAngle(a, z, R); return; }   // offsets switched off
        const double S = P_(a, a) + 2.0 * P_(a, b) + P_(b, b) + R;
        const Eigen::Matrix<double, N, 1> K = (P_.col(a) + P_.col(b)) / S;
        x_ += K * (z - x_(a) - x_(b));
        P_ -= K * (P_.row(a) + P_.row(b)).eval();
    }
};
#endif
