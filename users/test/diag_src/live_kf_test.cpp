// live_kf_test.cpp N OUT.csv : the PROPOSED RobotInterface (proposal_headers/, not shared/) on the real arm.
// Start() (calibration sweep + tare), then N passes of the 12 poses at speed 10, then 5 s still.
// A 100 Hz thread logs everything the new filter puts in RobotState.
#include <iostream>
#include <fstream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cstdlib>
#include "RobotInterface.hpp"
int main(int argc, char** argv) {
    int passes = argc > 1 ? std::atoi(argv[1]) : 2;
    std::ofstream out(argc > 2 ? argv[2] : "logs/live_kf.csv");
    out << "t,phase";
    for (int j = 1; j <= 6; j++) out << ",enc" << j;
    for (int j = 1; j <= 6; j++) out << ",kf" << j;
    for (int j = 1; j <= 5; j++) out << ",imu" << j;
    out << ",esp_ms,cmd_active,cmd_speed";
    for (int j = 1; j <= 6; j++) out << ",cmd_tgt" << j;
    for (int j = 1; j <= 5; j++) out << ",off" << j;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",miss_" << n;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",recal_" << n;
    for (int j = 1; j <= 5; j++) out << ",rej" << j;
    for (int j = 1; j <= 5; j++) out << ",dis" << j;
    out << "\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> phase{0};   // 0 start-up, 1..N passes, 99 still at the end
    auto t0 = std::chrono::steady_clock::now();
    std::thread logger([&]{
        auto next = std::chrono::steady_clock::now();
        while (run) {
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
            RobotState s = robot.GetState();
            out << std::fixed << std::setprecision(3) << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "," << phase;
            out << std::setprecision(4);
            for (double v : s.raw_encoders) out << "," << v;
            for (double v : s.ukf_angles) out << "," << v;
            for (double v : s.imu_joint_angles) out << "," << v;
            out << "," << s.imu_packet_ms << "," << s.cmd_active << "," << s.cmd_speed;
            for (double v : s.cmd_target) out << "," << v;
            for (double v : s.imu_offsets) out << "," << v;
            for (bool b : s.imu_missing) out << "," << b;
            for (bool b : s.imu_needs_recalibration) out << "," << b;
            for (bool b : s.imu_rejected) out << "," << b;
            for (bool b : s.imu_disagrees) out << "," << b;
            out << "\n";
        }
    });
    if (robot.Start() != 0) { run = false; logger.join(); return 1; }
    for (int i = 1; i <= passes; ++i) { phase = i; std::cout << "=== pass " << i << "/" << passes << std::endl; robot.CalibrateImus(); }
    phase = 99; std::this_thread::sleep_for(std::chrono::seconds(5));
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
