// ekf_step_dump.cpp LOG.csv T_MS : replay a recorded run through the EKF + gyro (FkQuatFilter.hpp) and print every
// number of the first predict / encoder / IMU / gyro update after time T_MS. For explaining the filter with real values.
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <Eigen/Dense>
#include "FkQuatFilter.hpp"
using namespace fkq;

static const Quat kMount[4] = {{0.0233, 0.9997, 0.0082, -0.0084}, {0.0115, 0.0267, -0.7168, -0.6967},
                               {0.5, 0.5, -0.5, -0.5}, {0.5193, 0.4853, -0.4868, 0.5078}};
static const char* SN[21] = {"th1", "th2", "th3", "th4", "th5", "th6", "w1", "w2", "w3", "w4", "w5", "w6",
                             "psi_a", "psi_f", "psi_w", "b2", "b3", "b4", "c_a", "c_f", "c_w"};

int main(int argc, char** argv) {
    std::ifstream in(argv[1]); const double T = std::stod(argv[2]);
    std::string line; std::getline(in, line);
    std::vector<std::string> hdr; { std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) hdr.push_back(f); }
    auto col = [&](const std::string& n) { return int(std::find(hdr.begin(), hdr.end(), n) - hdr.begin()); };
    const char* nm[4] = {"arm", "wrist", "base", "fore"};
    struct Row { double t, esp, et; double e[6]; Quat q[4]; Vec3 g[4]; };
    std::vector<Row> R;
    while (std::getline(in, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string f; while (std::getline(ss, f, ',')) v.push_back(f.empty() ? 0 : std::stod(f));
        if (v.size() < hdr.size() || v[col("phase")] < 1 || v[col("esp_ms")] <= 0) continue;
        Row r; r.t = v[col("t_ms")] / 1000; r.esp = v[col("esp_ms")] / 1000; r.et = v[col("enc_t_ms")];
        for (int j = 0; j < 6; j++) r.e[j] = v[col("enc" + std::to_string(j + 1))];
        for (int k = 0; k < 4; k++) { for (int c = 0; c < 4; c++) r.q[k][c] = v[col(std::string("raw_") + nm[k] + "_" + "wxyz"[c])];
                                      for (int c = 0; c < 3; c++) r.g[k][c] = v[col(std::string("gyro_") + nm[k] + "_" + "xyz"[c])]; }
        R.push_back(r);
    }
    double shift = 1e18; for (size_t i = 1; i < R.size(); i++) if (R[i].esp != R[i - 1].esp) shift = std::min(shift, R[i].t - R[i].esp);
    Quat ref[4]; { const double* e = R[0].e; const Quat link[4] = {LinkArm(e), LinkWrist(e), {1, 0, 0, 0}, LinkForearm(e)};
                   for (int k = 0; k < 4; k++) ref[k] = RefForTare(R[0].q[k], kMount[k], link[k]); }
    FKFilter f; f.Init(R[0].e);
    std::cout << std::fixed << std::setprecision(4);
    auto show = [&](const char* title) {
        std::cout << "  state " << title << ":";
        for (int i : {0, 1, 2, 7, 12, 15, 18}) std::cout << " " << SN[i] << "=" << f.x(i);
        std::cout << "\n  sigma (sqrt P diag):";
        for (int i : {0, 1, 2, 7, 12, 15, 18}) std::cout << " " << SN[i] << "=" << std::sqrt(f.P(i, i));
        std::cout << "\n";
    };
    bool done_enc = false, done_imu = false, done_pred = false;
    for (size_t i = 1; i < R.size(); i++) {
        const Row& r = R[i]; const double dt = r.t - R[i - 1].t;
        const bool dbg = r.t * 1000 >= T;
        if (dbg && !done_pred) { std::cout << "\n=== PREDICT, dt = " << dt * 1000 << " ms (t = " << r.t << " s)\n"; show("before"); }
        f.Predict(dt);
        if (dbg && !done_pred) { show("after"); done_pred = true; }
        if (r.et != R[i - 1].et) {
            if (dbg && !done_enc) {
                const int j = 1; Eigen::Matrix<double, 21, 1> h = Eigen::Matrix<double, 21, 1>::Zero();
                h(j) = 1; h(15) = -0.5 * f.s[0];
                const double y = r.e[j] - h.dot(f.x); const Eigen::Matrix<double, 21, 1> Ph = f.P * h;
                const double S = h.dot(Ph) + f.r_enc;
                std::cout << "\n=== ENCODER J2 = " << r.e[j] << " deg (age 0), direction s2 = " << f.s[0] << "\n";
                show("before");
                std::cout << "  h: 1 at th2, " << -0.5 * f.s[0] << " at b2 | predicted " << h.dot(f.x) << " | y = " << y
                          << " | S = " << h.dot(Ph) << " + R " << f.r_enc << " = " << S << "\n  K:";
                for (int q : {1, 7, 15, 19}) std::cout << " " << SN[q] << "=" << Ph(q) / S;
                std::cout << "\n";
            }
            f.UpdateEncoders(r.e, 0.0);
            if (dbg && !done_enc) { show("after"); done_enc = true; }
        }
        if (r.esp != R[i - 1].esp) {
            const double age = std::max(0.0, r.t - (r.esp + shift - 0.031)), gage = std::max(0.0, r.t - (r.esp + shift - 0.015));
            Quat al[4]; for (int k = 0; k < 4; k++) al[k] = Aligned(r.q[k], ref[k], kMount[k]);
            const Quat qb = Conj(al[2]);
            const Quat qm[3] = {Mul(qb, al[0]), Mul(qb, al[3]), Mul(qb, al[1])};
            const bool show_imu = dbg && done_enc && !done_imu;
            for (int k = 0; k < 3; k++) {
                if (show_imu && k == 0) {
                    const V3 y = -Zpred(k, f.x, age, qm[k]); const M3x H = Jacobian(k, f.x, age);
                    const Eigen::Matrix<double, 21, 3> PHt = f.P * H.transpose(); const M3 S = H * PHt + f.Rimu();
                    const Eigen::Matrix<double, 21, 3> K = PHt * S.inverse();
                    const Quat qp = Predict(k, f.x, age);
                    std::cout << "\n=== IMU (ARM) packet, age " << age * 1000 << " ms\n"; show("before");
                    std::cout << "  q_meas = [" << qm[0][0] << " " << qm[0][1] << " " << qm[0][2] << " " << qm[0][3] << "]  q_pred = ["
                              << qp[0] << " " << qp[1] << " " << qp[2] << " " << qp[3] << "]\n";
                    std::cout << "  y = Log(q_meas q_pred^-1) = " << y.transpose() << " deg\n";
                    for (int c : {0, 1, 7, 12, 18}) std::cout << "  H column " << SN[c] << " = " << H.col(c).transpose() << "\n";
                    std::cout << "  S =\n" << S << "\n";
                    for (int q : {0, 1, 7, 12, 18}) std::cout << "  K row " << SN[q] << " = " << K.row(q) << "  -> change " << (K.row(q) * y) << "\n";
                }
                f.UpdateImu(k, qm[k], age);
            }
            if (show_imu) show("after IMU");
            double th[6]; for (int j = 0; j < 6; j++) th[j] = f.x(j);
            const auto rate = JointRatesFromGyros(th, kMount[2], kMount[0], kMount[3], kMount[1], r.g[2], r.g[0], r.g[3], r.g[1]);
            if (show_imu) {
                const double S = f.P(7, 7) + f.r_gyro + (f.gyro_acc * gage) * (f.gyro_acc * gage);
                std::cout << "\n=== GYRO J2 speed = " << rate[1] << " deg/s, age " << gage * 1000 << " ms\n"
                          << "  predicted w2 = " << f.x(7) << " | y = " << rate[1] - f.x(7) << " | S = P_w2w2 " << f.P(7, 7) << " + r " << f.r_gyro
                          << " + (gyro_acc*age)^2 " << (f.gyro_acc * gage) * (f.gyro_acc * gage) << " = " << S
                          << "\n  K: th2=" << f.P(1, 7) / S << " w2=" << f.P(7, 7) / S << "\n";
            }
            f.UpdateGyroRates(rate, gage);
            if (show_imu) { show("after gyro"); done_imu = true; }
        }
        if (done_imu) break;
    }
}
