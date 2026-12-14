// home_test.cpp OUT.csv : PROPOSED RobotInterface (proposal_headers/). Start() (sweep + tare at home), then the
// same safe 12 poses at speed 10 with SendAngleCommand (no re-tare), back to 0, then 10 s still at home.
// A 100 Hz logger records everything; the error at home after the moves is the test.
#include <iostream>
#include <fstream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cmath>
#include "RobotInterface.hpp"

static bool WaitAt(RobotInterface& robot, const mycobot::Angles& target, double timeout_s) {
    auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));   // let the command be picked up
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < timeout_s) {
        RobotState s = robot.GetState();
        bool there = !s.cmd_active;
        for (int i = 0; i < 6; i++) if (std::fabs(s.raw_encoders[i] - target[i]) > 1.5) there = false;
        if (there) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

int main(int argc, char** argv) {
    std::ofstream out(argc > 1 ? argv[1] : "logs/home_test.csv");
    out << "t,phase";
    for (int j = 1; j <= 6; j++) out << ",enc" << j;
    for (int j = 1; j <= 6; j++) out << ",kf" << j;
    for (int j = 1; j <= 6; j++) out << ",vel" << j;
    for (int j = 1; j <= 5; j++) out << ",imu" << j;
    out << ",esp_ms,cmd_active";
    for (int j = 1; j <= 5; j++) out << ",off" << j;
    for (int j = 1; j <= 5; j++) out << ",rej" << j;
    for (int j = 1; j <= 5; j++) out << ",dis" << j;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",miss_" << n;
    out << "\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> phase{0};   // 0 Start(), 1 moves, 2 still at home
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
            for (double v : s.joint_velocities) out << "," << v;
            for (double v : s.imu_joint_angles) out << "," << v;
            out << "," << s.imu_packet_ms << "," << s.cmd_active;
            for (double v : s.imu_offsets) out << "," << v;
            for (bool b : s.imu_rejected) out << "," << b;
            for (bool b : s.imu_disagrees) out << "," << b;
            for (bool b : s.imu_missing) out << "," << b;
            out << "\n";
        }
    });
    if (robot.Start() != 0) { run = false; logger.join(); return 1; }
    static const mycobot::Angles poses[] = {
        {30, 0, 0, 0, 0, 0},     {-30, 0, 0, 0, 0, 0},  {0, 0, 25, 0, 0, 0},   {0, 0, -25, 0, 0, 0},
        {0, 20, 0, 0, 0, 0},     {0, 0, 0, -40, 0, 0},  {0, 0, 0, 0, 45, 0},
        {30, 10, -10, 20, -30, 0}, {-30, -15, 20, -25, 35, 0}, {15, 20, -35, 30, 40, 0}, {0, 0, 0, 0, 0, 0}};
    phase = 1;
    std::cout << "moves (no re-tare)..." << std::endl;
    for (const auto& p : poses) {
        robot.SendAngleCommand(p, 10);
        if (!WaitAt(robot, p, 30.0)) std::cout << "  timeout reaching a pose" << std::endl;
    }
    phase = 2;
    std::cout << "back at 0, holding still 10 s" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(10));
    RobotState s = robot.GetState();
    std::cout << std::fixed << std::setprecision(3) << "at home after the moves:\n  encoder   ";
    for (double v : s.raw_encoders) std::cout << std::setw(8) << v;
    std::cout << "\n  filter    "; for (double v : s.ukf_angles) std::cout << std::setw(8) << v;
    std::cout << "\n  IMU       "; for (double v : s.imu_joint_angles) std::cout << std::setw(8) << v;
    std::cout << "\n  offsets   "; for (double v : s.imu_offsets) std::cout << std::setw(8) << v;
    std::cout << std::endl;
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
