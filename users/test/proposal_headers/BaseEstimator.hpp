// BaseEstimator.hpp : planar state of the mobile base from the base IMU + wheel encoders (EKF).
// Frame: the arm base frame (cart forward = arm base +x, measured 2026-12-14; up = +z). World frame = where the
// cart was at start. Base IMU (ESP32 slot 2): its -z axis is cart forward, its +y axis is up (kImuMount[2]).
//
// State x (6): px, py [m] | psi [rad] heading | v [m/s] forward speed | b_a [m/s^2] forward accel bias |
//              b_g [rad/s] yaw-rate bias
// PREDICT (each IMU sample, a = forward linear acceleration, r = yaw rate):
//    v += (a - b_a) dt          psi += (r - b_g) dt          px += v cos(psi) dt     py += v sin(psi) dt
// UPDATES
//    wheels:   z = v_wheel (back wheels' mean count rate),                 R = r_wheel
//    stopped:  z = v = 0 (zero-velocity update, PWM 0 and wheels still),   R = r_zupt   -> measures b_a
//              z = r  (the gyro reading itself) with h = b_g,              R = r_gyro_still -> measures b_g
// The accelerometer gives the fast part (what happens between encoder packets, slip, bumps); the wheels and the
// stops keep velocity from drifting. Heading comes from the gyro only (the wheels can't measure turning well on
// a skid-steer cart), with its bias learned at every stop.
#pragma once
#include <cmath>
#include <Eigen/Dense>

class BaseEstimator {
public:
    using V6 = Eigen::Matrix<double, 6, 1>;
    using M6 = Eigen::Matrix<double, 6, 6>;
    enum { PX = 0, PY, PSI, V, BA, BG };

    // noise (tuned on logs/base_cycles.csv, 2026-12-14)
    double q_acc = 0.5 * 0.5;        // [(m/s^2)^2 s] IMU forward accel error (it reads ~70 % of the real peaks)
    double q_gyro = std::pow(0.2 * M_PI / 180, 2);    // [(rad/s)^2 s]
    double q_ba = 0.01 * 0.01;       // [(m/s^2)^2 / s] accel bias random walk (the BNO tilt error drifts slowly)
    double q_bg = std::pow(0.005 * M_PI / 180, 2);    // [(rad/s)^2 / s]
    double r_wheel = 0.03 * 0.03;    // [(m/s)^2] wheel speed (slip, count quantisation 7.5 mm/s per 20 ms)
    double r_zupt = 0.003 * 0.003;   // [(m/s)^2] standing still
    double r_gyro_still = std::pow(0.1 * M_PI / 180, 2);

    V6 x = V6::Zero();
    M6 P = M6::Zero();

    void Init(double ba0 = 0.0) {
        x.setZero();
        x(BA) = ba0;
        P.setZero();
        P(PSI, PSI) = 1e-6;
        P(V, V) = 1e-4;
        P(BA, BA) = 0.5 * 0.5;                 // the BNO tilt error can leak ~0.6 m/s^2 (seen at rest)
        P(BG, BG) = std::pow(0.5 * M_PI / 180, 2);
    }
    // a: forward linear acceleration [m/s^2], r: yaw rate [rad/s], over dt [s]
    void Predict(double a, double r, double dt) {
        if (dt <= 0) return;
        const double c = std::cos(x(PSI)), s = std::sin(x(PSI));
        M6 F = M6::Identity();
        F(PX, PSI) = -x(V) * s * dt; F(PX, V) = c * dt;
        F(PY, PSI) = x(V) * c * dt;  F(PY, V) = s * dt;
        F(PSI, BG) = -dt;
        F(V, BA) = -dt;
        x(PX) += x(V) * c * dt;
        x(PY) += x(V) * s * dt;
        x(PSI) += (r - x(BG)) * dt;
        x(V) += (a - x(BA)) * dt;
        P = F * P * F.transpose();
        P(V, V) += q_acc * dt;
        P(PSI, PSI) += q_gyro * dt;
        P(BA, BA) += q_ba * dt;
        P(BG, BG) += q_bg * dt;
    }
    void UpdateWheelSpeed(double v_wheel) { Scalar(V, v_wheel, r_wheel); }
    void UpdateStill(double r_meas) {
        Scalar(V, 0.0, r_zupt);
        Scalar(BG, r_meas, r_gyro_still);
    }
    double Accel(double a_meas) const { return a_meas - x(BA); }  // bias-corrected forward acceleration

private:
    void Scalar(int i, double z, double R) {  // measurement of one state
        const V6 Ph = P.col(i);
        const double S = Ph(i) + R;
        const V6 K = Ph / S;
        x += K * (z - x(i));
        P -= K * Ph.transpose();
        P = 0.5 * (P + P.transpose());
    }
};
