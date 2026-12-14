// dropout_test.cpp N : Start() (one calibration sweep) then N more sweeps, looking for IMU dropouts.
// Build against diag_headers/ (prints ESP32 "MSG," lines and zeroed slots). A 20 Hz monitor thread prints
// every change in any IMU's calibration byte; a gyro level falling from 3 to 0 means the IMU was restarted.
#include <iostream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cstdlib>
#include "RobotInterface.hpp"

int main(int argc, char** argv) {
    int passes = argc > 1 ? std::atoi(argv[1]) : 10;
    static const char* nm[4] = {"ARM", "WRIST", "BASE", "FOREARM"};
    RobotInterface robot;
    std::atomic<bool> run{true};
    std::atomic<int> pass{0};
    auto t0 = std::chrono::steady_clock::now();
    auto secs = [&]{ return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    std::thread mon([&]{
        int last[4] = {-1, -1, -1, -1};
        while (run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            auto* mux = robot.DiagMux(); if (!mux) continue;
            for (int k = 0; k < 4; ++k) {
                int c = mux->imu_array[k].GetCalibration();
                if (c != last[k]) {
                    bool restart = last[k] >= 0 && ((last[k] >> 4) & 3) == 3 && ((c >> 4) & 3) == 0;
                    std::cout << "  [cal " << std::fixed << std::setprecision(2) << secs() << " s, pass " << pass << "] " << nm[k]
                              << " " << (c >> 6) << "/" << ((c >> 4) & 3) << "/" << ((c >> 2) & 3) << "/" << (c & 3)
                              << (restart ? "   <-- gyro 3->0: IMU RESTARTED?" : "") << std::endl;
                    last[k] = c;
                }
            }
        }
    });
    if (robot.Start() != 0) { run = false; mon.join(); return 1; }
    for (int i = 1; i <= passes; ++i) {
        pass = i;
        std::cout << "=== pass " << i << "/" << passes << " at " << std::setprecision(1) << secs() << " s" << std::endl;
        robot.CalibrateImus();
    }
    run = false; mon.join();
    robot.Stop();
    std::cout << "Done after " << std::setprecision(1) << secs() << " s" << std::endl;
}
