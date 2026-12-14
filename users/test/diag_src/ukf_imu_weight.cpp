// Does today's ArmUKF IMU update move the estimate at all? IMUs consistently say J2 and J5 are 5 deg
// more than the encoders, for 5 s. Case A: encoders at 20 Hz. Case B: no encoder updates (IMU only).
#include <iostream>
#include <iomanip>
#include "RobotInterface.hpp"
int main() {
    mycobot::Angles enc = {10, 15, -20, 25, 30, 0};
    Eigen::Matrix<double,6,1> e; for (int i=0;i<6;i++) e(i)=enc[i];
    Eigen::Matrix<double,6,1> ei = e; ei(1) += 5; ei(4) += 5;
    auto q2 = ComputeDhQuaternion2(ei(0), ei(1)); auto q5 = ComputeDhQuaternion5(ei);
    for (int withEnc = 1; withEnc >= 0; --withEnc) {
        ArmUKF f; f.InitState(enc);
        for (int step = 0; step < 500; step++) {
            f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
            f.UpdateIMU(q2, q5);
            if (withEnc && step % 5 == 0) f.UpdateEncoders(enc);
        }
        auto a = f.GetFilteredAngles();
        std::cout << (withEnc ? "with encoders: " : "IMU only:      ") << "filtered - encoder [deg]:";
        for (int j=0;j<6;j++) std::cout << std::setw(8) << std::fixed << std::setprecision(3) << a[j]-enc[j];
        std::cout << "   (IMUs say J2 +5, J5 +5)\n";
    }
}
