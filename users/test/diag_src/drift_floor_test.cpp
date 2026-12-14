// drift_floor_test.cpp OUT.csv : PROPOSED RobotInterface (proposal_headers/). Arm on the floor (no table shake).
//  1. Pure drift: 300 s still at home right after Start().
//  2. Arm-made shake: each joint J1..J5 jiggles +-5 deg around 0 (speed 10, new command every 0.6 s,
//     8 cycles), then all joints together for 20 s. 120 s still after the per-joint shakes, 60 s at the end.
// Phases: 0 Start(), 1 quiet, 2 shake one joint (round = joint), 3 quiet, 4 shake all, 5 quiet.
// Logs encoders, filter, IMU joint angles and each IMU's linear acceleration at 100 Hz.
#include <iostream>
#include <fstream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cmath>
#include <mutex>
#include <memory>
#include <vector>
#include <array>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#define private public   // test only: read the IMU mux's linear acceleration (no accessor in RobotInterface)
#include "RobotInterface.hpp"
#undef private

static bool WaitAt(RobotInterface& robot, const mycobot::Angles& target, double timeout_s) {
    auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < timeout_s) {
        RobotState s = robot.GetState();
        bool there = true;   // encoders only (the 1 deg cmd_active check can hang when a servo stops 1.1 short)
        for (int i = 0; i < 6; i++) if (std::fabs(s.raw_encoders[i] - target[i]) > 1.5) there = false;
        if (there) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

static void Countdown(const char* what, int seconds) {
    for (int s = seconds; s > 0; s -= 10) {
        std::cout << "  " << what << "  " << s << " s left" << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(std::min(10, s)));
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argc > 1 ? argv[1] : "logs/drift_shake.csv");
    out << "t,phase,round";
    for (int j = 1; j <= 6; j++) out << ",enc" << j;
    for (int j = 1; j <= 6; j++) out << ",kf" << j;
    for (int j = 1; j <= 6; j++) out << ",vel" << j;
    for (int j = 1; j <= 5; j++) out << ",imu" << j;
    out << ",esp_ms";
    for (int j = 1; j <= 5; j++) out << ",off" << j;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",ax_" << n << ",ay_" << n << ",az_" << n;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",cal_" << n;
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",miss_" << n;
    out << "\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> phase{0}, round{0};
    auto t0 = std::chrono::steady_clock::now();
    std::thread logger([&]{
        auto next = std::chrono::steady_clock::now();
        while (run) {
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
            RobotState s = robot.GetState();
            out << std::fixed << std::setprecision(3) << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()
                << "," << phase << "," << round << std::setprecision(4);
            for (double v : s.raw_encoders) out << "," << v;
            for (double v : s.ukf_angles) out << "," << v;
            for (double v : s.joint_velocities) out << "," << v;
            for (double v : s.imu_joint_angles) out << "," << v;
            out << "," << s.imu_packet_ms;
            for (double v : s.imu_offsets) out << "," << v;
            const sensor::ImuMultiplexer* mux = robot.imu_mux_.get();
            for (int k = 0; k < sensor::NUM_IMUS; k++) {
                if (mux) out << "," << mux->imu_array[k].GetAccelX() << "," << mux->imu_array[k].GetAccelY() << "," << mux->imu_array[k].GetAccelZ();
                else out << ",0,0,0";
            }
            for (int k = 0; k < sensor::NUM_IMUS; k++) out << "," << (mux ? int(mux->imu_array[k].GetCalibration()) : 0);
            for (bool b : s.imu_missing) out << "," << b;
            out << "\n";
        }
    });
    if (robot.Start() != 0) { run = false; logger.join(); return 1; }

    const mycobot::Angles home = {0, 0, 0, 0, 0, 0};
    auto report = [&](const char* tag) {
        RobotState s = robot.GetState();
        std::cout << std::fixed << std::setprecision(2) << "  " << tag << "  IMU - encoder:";
        for (int j = 0; j < 5; j++) std::cout << std::setw(7) << s.imu_joint_angles[j] - s.raw_encoders[j];
        std::cout << std::endl;
    };
    robot.SendAngleCommand(home, 10); WaitAt(robot, home, 30.0);
    std::this_thread::sleep_for(std::chrono::seconds(3));
    report("start");
    phase = 1;
    std::cout << "\n=== QUIET 300 s (drift only) ===" << std::endl;
    for (int k = 0; k < 10; k++) { std::this_thread::sleep_for(std::chrono::seconds(30)); report(("t+" + std::to_string(30 * (k + 1)) + "s").c_str()); }

    std::cout << "\n=== SHAKE each joint +-5 deg. KEEP CLEAR OF THE ARM ===" << std::endl;
    for (int j = 0; j < 5; j++) {
        phase = 2; round = j + 1;
        for (int c = 0; c < 8; c++) {
            mycobot::Angles a = home; a[j] = (c % 2 == 0) ? 5.0 : -5.0;
            robot.SendAngleCommand(a, 10);
            std::this_thread::sleep_for(std::chrono::milliseconds(600));
        }
        robot.SendAngleCommand(home, 10); WaitAt(robot, home, 30.0);
        phase = 3;
        std::this_thread::sleep_for(std::chrono::seconds(5));
        report(("after J" + std::to_string(j + 1)).c_str());
    }
    std::cout << "\n=== QUIET 120 s ===" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(120));
    report("after 120 s quiet");

    std::cout << "\n=== SHAKE all joints together 20 s. KEEP CLEAR ===" << std::endl;
    phase = 4; round = 0;
    for (int c = 0; c < 34; c++) {
        double s = (c % 2 == 0) ? 5.0 : -5.0;
        mycobot::Angles a = {s, -s, s, -s, s, 0};
        robot.SendAngleCommand(a, 10);
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
    }
    robot.SendAngleCommand(home, 10); WaitAt(robot, home, 30.0);
    phase = 5;
    std::cout << "\n=== QUIET 60 s ===" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(5)); report("after shake-all");
    std::this_thread::sleep_for(std::chrono::seconds(55)); report("end");
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
