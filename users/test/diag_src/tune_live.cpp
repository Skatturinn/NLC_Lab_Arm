// tune_live.cpp : re-runs ArmKF on the IMU joint angles + encoders logged by live_kf_test (after Start()),
// for several offset-learning settings. Tare = first sample of pass 1 (offsets reset there, as in the live run).
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <iomanip>
#include "ArmKF.hpp"
int main(int, char** argv) {
    std::ifstream in(argv[1]); std::string line; std::getline(in, line);
    std::vector<std::vector<double>> R;
    while (std::getline(in, line)) { std::stringstream ss(line); std::string f; std::vector<double> v; while (std::getline(ss, f, ',')) v.push_back(std::stod(f)); R.push_back(v); }
    // columns: t phase enc1-6 (2..7) kf1-6 (8..13) imu1-5 (14..18)
    size_t s0 = 0; while (R[s0][1] < 1) s0++;
    // still mask
    std::vector<bool> still(R.size(), false);
    for (size_t i = 50; i + 50 < R.size(); i++) { bool s = true; for (size_t k = i-50; k <= i+50 && s; k++) for (int j = 0; j < 5; j++) if (std::fabs(R[k][2+j]-R[i][2+j]) > 0.15) { s = false; break; } still[i] = s; }
    std::cout << " q_bias  p_bias0 | still mean   max | moving: vs next encoder | worst |est-enc| | IMU rejections J1..J5\n";
    for (double qb : {1e-3, 1e-4, 1e-5, 1e-6}) for (double p0 : {0.1, 0.01}) {
        ArmKF f; f.q_bias = qb; f.p_bias0 = p0;
        std::array<double,6> e0; for (int j = 0; j < 6; j++) e0[j] = R[s0][2+j];
        f.InitState(e0); f.ResetImuOffsets();
        double sm = 0, smax = 0, worst = 0, pe = 0; int sn = 0, pn = 0; std::array<int,5> rej{};
        for (size_t i = s0; i < R.size(); i++) {
            if (R[i][1] != R[i-1][1] && i > s0 && R[i][1] < 99) f.ResetImuOffsets();   // CalibrateImus re-tared each pass
            f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
            bool enc = (i - s0) % 5 == 0;
            if (i + 1 < R.size() && (i + 1 - s0) % 5 == 0 && !still[i]) { auto a = f.GetFilteredAngles(); for (int j = 0; j < 5; j++) { double d = a[j]-R[i+1][2+j]; pe += d*d; pn++; } }
            std::array<double,6> e; for (int j = 0; j < 6; j++) e[j] = R[i][2+j];
            if (enc) f.UpdateEncoders(e);
            std::array<double,5> im; for (int j = 0; j < 5; j++) im[j] = R[i][14+j];
            auto r = f.UpdateImuAngles(im, {true,true,true,true,true}); for (int j = 0; j < 5; j++) rej[j] += r[j];
            auto a = f.GetFilteredAngles();
            for (int j = 0; j < 5; j++) { double d = std::fabs(a[j]-e[j]); worst = std::max(worst, d); if (still[i]) { sm += d; sn++; smax = std::max(smax, d); } }
        }
        std::cout << std::scientific << std::setprecision(0) << std::setw(7) << qb << std::fixed << std::setprecision(2) << std::setw(9) << p0 << " | "
                  << std::setprecision(3) << std::setw(10) << sm/sn << std::setw(6) << smax << " | " << std::setw(22) << std::sqrt(pe/pn) << " | " << std::setw(15) << worst << " | ";
        for (int x : rej) std::cout << x << " "; std::cout << "\n";
    }
}
