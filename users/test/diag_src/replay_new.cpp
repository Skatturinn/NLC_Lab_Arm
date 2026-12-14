// replay_new.cpp LOG.csv OUT.csv [faults] : the PROPOSED filter (proposal_headers/: ImuState with hold/missing/
// restart flag, ImuJoints, ArmKF), all four IMUs, exactly as the proposed RobotInterface loop runs them.
// Also runs an encoder-only filter for comparison.
#include <iomanip>
#include "ImuSensor.hpp"
#include "ImuJoints.hpp"
#include "ArmKF.hpp"
#include "replay_common.hpp"
#include <cstdlib>
using namespace imujoints;
int main(int argc, char** argv) {
    auto R = LoadLog(argv[1]); int fault = argc > 3 ? std::atoi(argv[3]) : -1; if (fault >= 0) InjectFaults(R, fault);
    std::ofstream out(argv[2]);
    out << "t,enc1,enc2,enc3,enc4,enc5,est1,est2,est3,est4,est5,imu1,imu2,imu3,imu4,imu5,off1,off2,off3,off4,off5,encOnly1,encOnly2,encOnly3,encOnly4,encOnly5,miss_wrist,recal_wrist,rej1,rej2,rej3,rej4,rej5\n";
    const Quat M[4] = {{0.0, 1.0, 0.0, 0.0}, {0.0, 0.0, 0.7071, 0.7071}, {0.5, 0.5, -0.5, -0.5}, {0.5, 0.5, -0.5, 0.5}};
    sensor::ImuState imu[4]; Quat ref[4];
    size_t tare = TareRow(R); ArmKF f, fe; f.InitState(R[tare].e); fe.InitState(R[tare].e);
    double us = 0; long n = 0;
    for (size_t i = tare; i < R.size(); i++) {
        for (int k = 0; k < 4; k++) { sensor::SensorData d{}; for (int c = 0; c < 4; c++) d.quat[c] = R[i].q[k][c]; d.calibration = R[i].cal[k];
            if (imu[k].UpdateData(d, 0)) std::cerr << "t=" << R[i].t << " IMU " << sensor::IMU_NAMES[k] << " restart detected -> recalibration flag\n"; }
        if (i == tare) {   // TareImusFromEncoders()
            const double* e = R[i].e.data(); Quat link[4] = {LinkArm(e), LinkWrist(e), {1,0,0,0}, LinkForearm(e)};
            for (int k = 0; k < 4; k++) ref[k] = RefForTare(imu[k].GetNormalizedQuaternion(), M[k], link[k]);
        }
        auto t0 = std::chrono::steady_clock::now();
        f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
        bool enc = (i - tare) % 5 == 0 && R[i].enc_ok;
        if (enc) f.UpdateEncoders(R[i].e);
        Quat al[4]; bool miss[4];
        for (int k = 0; k < 4; k++) { al[k] = Aligned(imu[k].GetNormalizedQuaternion(), ref[k], M[k]); miss[k] = imu[k].IsMissing(); }
        auto deg = JointsFromImus(al[2], al[0], al[3], al[1]);
        bool ba = !miss[2] && !miss[0], af = !miss[0] && !miss[3], fw = !miss[3] && !miss[1];
        auto rej = f.UpdateImuAngles(deg, {ba, ba, af, fw, fw});
        us += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count(); n++;
        fe.Predict(0.01, Eigen::Matrix<double,6,1>::Zero()); if (enc) fe.UpdateEncoders(R[i].e);
        auto a = f.GetFilteredAngles(); auto b = f.GetImuOffsets(); auto c = fe.GetFilteredAngles();
        out << std::fixed << std::setprecision(4) << R[i].t;
        for (int j = 0; j < 5; j++) out << "," << R[i].e[j];
        for (int j = 0; j < 5; j++) out << "," << a[j];
        for (int j = 0; j < 5; j++) out << "," << deg[j];
        for (int j = 0; j < 5; j++) out << "," << b[j];
        for (int j = 0; j < 5; j++) out << "," << c[j];
        out << "," << miss[1] << "," << imu[1].NeedsRecalibration(); for (bool r : rej) out << "," << r; out << "\n";
    }
    std::cout << "proposed filter: " << std::setprecision(2) << us / n << " us per 10 ms step (joint angles from 4 IMUs + filter)\n";
}
