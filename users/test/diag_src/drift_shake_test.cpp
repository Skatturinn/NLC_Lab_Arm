// drift_shake_test.cpp OUT.csv : PROPOSED RobotInterface (proposal_headers/). Two questions:
//  1. Do the IMU joint angles drift away from the encoders after the tare?
//     -> 60 s quiet at home (drift with no motion), then 5 rounds of: one pose, back to 0, 10 s still
//        (IMU - encoder at home after each round).
//  2. Does table shake (typing / writing on the table) show up as joint motion the encoders miss?
//     -> 60 s at home while someone taps / types on the table, between two quiet periods.
// Phases: 0 Start(), 1 quiet, 2 TAP, 3 quiet, 4 moving, 5 still at home after a round.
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

    phase = 1;
    std::cout << "\n=== QUIET: please do not touch the table (60 s) ===" << std::endl;
    Countdown("quiet", 60);
    phase = 2;
    std::cout << "\n=== NOW TAP / TYPE / WRITE ON THE TABLE, like normal use (60 s) ===" << std::endl;
    Countdown("TAP", 60);
    phase = 3;
    std::cout << "\n=== STOP: quiet again (30 s) ===" << std::endl;
    Countdown("quiet", 30);

    static const mycobot::Angles poses[] = {
        {30, 10, -10, 20, -30, 0}, {-30, -15, 20, -25, 35, 0}, {15, 20, -35, 30, 40, 0},
        {0, 0, 25, -40, 45, 0},    {-20, 15, -25, 25, -40, 0}};
    const mycobot::Angles home = {0, 0, 0, 0, 0, 0};
    std::cout << "\n=== 5 rounds: one pose, back to 0, 10 s still. KEEP CLEAR OF THE ARM ===" << std::endl;
    for (int r = 0; r < 5; r++) {
        round = r + 1;
        phase = 4;
        robot.SendAngleCommand(poses[r], 10);
        if (!WaitAt(robot, poses[r], 30.0)) std::cout << "  timeout reaching pose " << r + 1 << std::endl;
        robot.SendAngleCommand(home, 10);
        if (!WaitAt(robot, home, 30.0)) std::cout << "  timeout returning home" << std::endl;
        phase = 5;
        std::this_thread::sleep_for(std::chrono::seconds(10));
        RobotState s = robot.GetState();
        std::cout << std::fixed << std::setprecision(2) << "  round " << r + 1 << " at home, IMU - encoder:";
        for (int j = 0; j < 5; j++) std::cout << std::setw(7) << s.imu_joint_angles[j] - s.raw_encoders[j];
        std::cout << std::endl;
    }
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
