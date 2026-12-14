// record_joints.cpp N OUT.csv : Start(false) (no sweep), then N passes of the 12 calibration poses at speed 10.
// A 100 Hz thread logs: t, encoders J1..J6, and for each IMU (ARM, WRIST, BASE, FOREARM) the raw
// quaternion exactly as received (zeros included) and the calibration byte. Built against diag_headers/.
#include <iostream>
#include <fstream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cstdlib>
#include "RobotInterface.hpp"
int main(int argc, char** argv) {
    int passes = argc > 1 ? std::atoi(argv[1]) : 3;
    std::ofstream out(argc > 2 ? argv[2] : "logs/joints.csv");
    out << "t,e1,e2,e3,e4,e5,e6";
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << "," << n << "_w," << n << "_x," << n << "_y," << n << "_z," << n << "_cal";
    out << ",pass\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> pass{0};
    auto t0 = std::chrono::steady_clock::now();
    std::thread logger([&]{
        auto next = std::chrono::steady_clock::now();
        while (run) {
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
            auto* mux = robot.DiagMux(); if (!mux) continue;
            RobotState s = robot.GetState();
            out << std::fixed << std::setprecision(4) << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            out << std::setprecision(3); for (double v : s.raw_encoders) out << "," << v;
            out << std::setprecision(6);
            for (int k = 0; k < 4; ++k) { auto q = mux->imu_array[k].GetMappedQuaternion(); out << "," << q[0] << "," << q[1] << "," << q[2] << "," << q[3] << "," << int(mux->imu_array[k].GetCalibration()); }
            out << "," << pass << "\n";
        }
    });
    if (robot.Start(false) != 0) { run = false; logger.join(); return 1; }
    std::this_thread::sleep_for(std::chrono::seconds(3));
    for (int i = 1; i <= passes; ++i) { pass = i; std::cout << "=== pass " << i << "/" << passes << std::endl; robot.CalibrateImus(); }
    pass = 0; std::this_thread::sleep_for(std::chrono::seconds(2));
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
