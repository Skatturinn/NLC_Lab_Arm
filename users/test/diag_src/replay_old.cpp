// replay_old.cpp LOG.csv OUT.csv [faults] : the CURRENT filter (shared/ ArmUKF + ImuState, arm and wrist IMUs).
#include <iomanip>
#include "RobotInterface.hpp"
#include "replay_common.hpp"
#include <cstdlib>
int main(int argc, char** argv) {
    auto R = LoadLog(argv[1]); int fault = argc > 3 ? std::atoi(argv[3]) : -1; if (fault >= 0) InjectFaults(R, fault);
    std::ofstream out(argv[2]); out << "t,enc1,enc2,enc3,enc4,enc5,est1,est2,est3,est4,est5\n";
    sensor::ImuState imu[2]; imu[0].SetMountingRotation(0.0, 1.0, 0.0, 0.0); imu[1].SetMountingRotation(0.0, 0.0, 0.7071, 0.7071);
    size_t tare = TareRow(R); ArmUKF f; f.InitState(R[tare].e);
    double us = 0; long n = 0;
    for (size_t i = tare; i < R.size(); i++) {
        for (int k = 0; k < 2; k++) { sensor::SensorData d{}; for (int c = 0; c < 4; c++) d.quat[c] = R[i].q[k][c]; d.calibration = R[i].cal[k]; imu[k].UpdateData(d, 0); }
        if (i == tare) {   // Start(): dynamic tare from the encoders
            Eigen::Matrix<double,6,1> ev; for (int j = 0; j < 6; j++) ev(j) = R[i].e[j];
            imu[0].TareQuat(ComputeDhQuaternion2(R[i].e[0], R[i].e[1])); imu[1].TareQuat(ComputeDhQuaternion5(ev));
        }
        auto t0 = std::chrono::steady_clock::now();
        f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
        f.UpdateIMU(imu[0].GetAlignedQuaternion(), imu[1].GetAlignedQuaternion());
        if ((i - tare) % 5 == 0 && R[i].enc_ok) f.UpdateEncoders(R[i].e);
        us += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(); n++;
        auto a = f.GetFilteredAngles();
        out << std::fixed << std::setprecision(4) << R[i].t; for (int j = 0; j < 5; j++) out << "," << R[i].e[j]; for (int j = 0; j < 5; j++) out << "," << a[j]; out << "\n";
    }
    std::cout << "current filter: " << std::setprecision(2) << us / n << " us per 10 ms step\n";
}
