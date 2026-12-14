// What does today's ArmUKF do with ONE zero IMU packet? (offline, uses the real shared headers)
// Arm still at a pose; 100 Hz predict + IMU update, encoders at 20 Hz. At t = 2 s one packet of the
// ARM or WRIST IMU is all zero. ImuState turns a zero quaternion into identity before the tare/mount,
// so the aligned quaternion jumps; we reproduce that jump with the real ImuState code.
#include <iostream>
#include <iomanip>
#include "RobotInterface.hpp"
using Q = std::array<double,4>;
static Q MultiplyQuat(const Q& a, const Q& b){ // Hamilton product
    return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]}; }
static Q Conj(const Q& q){ return {q[0],-q[1],-q[2],-q[3]}; }
static double AngDeg(const Q& a, const Q& b){ double d=std::fabs(a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3]); return 2*std::acos(std::min(1.0,d))*180/M_PI; }
static sensor::SensorData Pkt(const Q& q){ sensor::SensorData d{}; for(int i=0;i<4;i++) d.quat[i]=q[i]; d.calibration=0xF3; return d; }

int main() {
    // real raw readings at home from the 2026-12-09 logs (ARM slot 0, WRIST slot 1)
    const Q raw[2] = {{0.02673, 0.82404, 0.56592, -0.00336}, {0.68170, 0.70465, -0.14960, -0.12787}};
    const Q mount[2] = {{0,1,0,0}, {0,0,0.7071,0.7071}};
    mycobot::Angles enc = {10, 15, -20, 25, 30, 0};
    Eigen::Matrix<double,6,1> e; for (int i=0;i<6;i++) e(i)=enc[i];
    const Q truth[2] = {ComputeDhQuaternion2(enc[0], enc[1]), ComputeDhQuaternion5(e)};
    Q bad[2];
    for (int k=0;k<2;k++) {   // relative jump the real ImuState produces when one packet is all zero
        sensor::ImuState s; s.SetMountingRotation(mount[k][0],mount[k][1],mount[k][2],mount[k][3]);
        s.UpdateData(Pkt(raw[k]),1); s.TareQuat(truth[k]);
        Q good = s.GetAlignedQuaternion(); s.UpdateData(Pkt({0,0,0,0}),2); Q zero = s.GetAlignedQuaternion();
        Q rel = MultiplyQuat(zero, Conj(good)); bad[k] = MultiplyQuat(rel, truth[k]);
        std::cout << (k? "WRIST":"ARM") << " zero packet makes the aligned quaternion jump " << std::fixed << std::setprecision(1) << AngDeg(good, zero) << " deg\n";
    }
    for (int imu_only = 0; imu_only < 2; imu_only++) for (int which = 0; which < 2; which++) {
        ArmUKF f; f.InitState(enc);
        double worst[6] = {0}; double t_back = -1;
        for (int step = 0; step < 500; step++) {
            double t = step * 0.01;
            f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
            Q q2 = truth[0], q5 = truth[1];
            if (step == 200) { if (which==0) q2 = bad[0]; else q5 = bad[1]; }
            f.UpdateIMU(q2, q5);
            if (step % 5 == 0 && !imu_only) f.UpdateEncoders(enc);
            auto a = f.GetFilteredAngles(); double m = 0;
            for (int j=0;j<6;j++){ double d=std::fabs(a[j]-enc[j]); if (step>=200) worst[j]=std::max(worst[j],d); m=std::max(m,d); }
            if (step > 200 && t_back < 0 && m < 0.1) t_back = t - 2.0;
        }
        std::cout << (imu_only ? "\n[no encoder updates]" : "\n[encoders at 20 Hz]") << " one zero " << (which? "WRIST":"ARM") << " packet at t=2 s -> largest filtered-angle error per joint [deg]:\n ";
        for (int j=0;j<6;j++) std::cout << "  J" << j+1 << " " << std::setprecision(2) << worst[j];
        std::cout << "\n  back within 0.1 deg after " << (t_back<0? std::string("> 3 s") : std::to_string(int(t_back*1000))+" ms") << "\n";
    }
}
