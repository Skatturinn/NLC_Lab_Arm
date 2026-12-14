// forearm_cal.cpp : PROPOSED RobotInterface (2026-12-13). Calibrate the FOREARM BNO055 accelerometer with the
// motion that reached level 3 twice in gyro sweeps: J2 0 -> +30 -> 0 and J3 0 -> +30 -> 0 (and -30), 1 s holds,
// speed 10, repeated. Sends CALSAVE the moment the forearm accelerometer is at 3, then tares. Ends at home.
#include <iostream>
#include <thread>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#define private public   // test only: MoveAndWait and the IMU calibration bytes
#include "RobotInterface.hpp"

int main() {
    RobotInterface robot;
    if (robot.Start(false) != 0) return 1;
    auto acc = [&]() { return (robot.imu_mux_->imu_array[3].GetCalibration() >> 2) & 3; };
    const mycobot::Angles home{0, 0, 0, 0, 0, 0};
    std::cout << "going to 0 (speed 10). KEEP CLEAR OF THE ARM" << std::endl;
    robot.MoveAndWait(home, 10, 30.0);
    const mycobot::Angles seq[] = {{0, 30, 0, 0, 0, 0}, {0, 0, 30, 0, 0, 0}, {0, 0, -30, 0, 0, 0}, {0, -30, 0, 0, 0, 0}};
    bool saved = false;
    auto t0 = std::chrono::steady_clock::now();
    for (int round = 0; round < 6 && !saved; ++round) {
        for (const auto& p : seq) {
            for (int r = 0; r < 3 && !saved; ++r) {
                robot.MoveAndWait(p, 10, 15.0);  std::this_thread::sleep_for(std::chrono::seconds(1));
                const int a1 = acc();
                robot.MoveAndWait(home, 10, 15.0); std::this_thread::sleep_for(std::chrono::seconds(1));
                const int a2 = acc();
                const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                std::cout << "  t " << int(t) << " s  J2 " << p[1] << " J3 " << p[2] << ": forearm accel " << a1 << " -> " << a2 << std::endl;
                if (a2 == 3 || a1 == 3) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    if (acc() == 3 && robot.imu_mux_->RequestCalibrationSave()) { saved = true; std::this_thread::sleep_for(std::chrono::milliseconds(1500)); }
                }
            }
            if (saved) break;
        }
    }
    std::cout << (saved ? "FOREARM accelerometer at 3: saved" : "FOREARM accelerometer did not reach 3") << std::endl;
    robot.MoveAndWait(home, 10, 30.0);
    robot.TareImusFromEncoders();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    robot.Stop();
    return 0;
}
