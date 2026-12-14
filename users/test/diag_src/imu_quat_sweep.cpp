// imu_quat_sweep.cpp OUT.csv : PROPOSED RobotInterface. Where does each IMU's error come from: tilt or heading?
// Start(false), go to 0, re-tare at 0, then (speed 10, 2 s holds):
//   phase 1: each joint J1..J5: 0 -> +30 -> 0 -> -30 -> 0, twice
//   phase 2: combined poses (J2/J3 tilted while J1/J4/J5 move) and back to 0
// Logs at 100 Hz: encoders (+ read time), each IMU's raw BNO055 quaternion and its aligned quaternion
// (link rotation in the base frame, from the tare), IMU joint angles, packet time, calibration.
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
#define private public   // test only: read the encoder read time and the IMU packet time
#include "RobotInterface.hpp"
#undef private

static bool WaitAt(RobotInterface& robot, const mycobot::Angles& target, double timeout_s) {
    auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < timeout_s) {
        RobotState s = robot.GetState();
        bool there = true;
        for (int i = 0; i < 6; i++) if (std::fabs(s.raw_encoders[i] - target[i]) > 1.5) there = false;
        if (there) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

int main(int argc, char** argv) {
    std::ofstream out(argc > 1 ? argv[1] : "logs/imu_quat_sweep.csv");
    out << "t_ms,phase,step,enc_t_ms,imu_t_ms";
    for (int j = 1; j <= 6; j++) out << ",enc" << j;
    for (int j = 1; j <= 5; j++) out << ",imu" << j;
    const char* names[4] = {"arm", "wrist", "base", "fore"};
    for (const char* n : names) for (const char* c : {"w", "x", "y", "z"}) out << ",raw_" << n << "_" << c;
    for (const char* n : names) for (const char* c : {"w", "x", "y", "z"}) out << ",al_" << n << "_" << c;
    out << ",esp_ms";
    for (const char* n : names) out << ",cal_" << n;
    out << "\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> phase{0}, step{0};
    const auto t0 = std::chrono::steady_clock::now();
    const double t0_s = std::chrono::duration<double>(t0.time_since_epoch()).count();
    std::thread logger([&]{
        auto next = std::chrono::steady_clock::now();
        while (run) {
            next += std::chrono::milliseconds(10);
            std::this_thread::sleep_until(next);
            RobotState s = robot.GetState();
            std::chrono::steady_clock::time_point et;
            { std::lock_guard<std::mutex> lk(robot.encoder_mutex_); et = robot.latest_encoders_time_; }
            const double enc_t = et.time_since_epoch().count() ? std::chrono::duration<double, std::milli>(et - t0).count() : 0.0;
            const auto* mux = robot.imu_mux_.get();
            const double imu_t = (mux && s.imu_packet_ms) ? (mux->PacketTime(s.imu_packet_ms) - t0_s) * 1000.0 : 0.0;
            out << std::fixed << std::setprecision(1) << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()
                << "," << phase << "," << step << "," << enc_t << "," << imu_t << std::setprecision(4);
            for (double v : s.raw_encoders) out << "," << v;
            for (double v : s.imu_joint_angles) out << "," << v;
            std::array<imujoints::Quat, 4> raw{}, al{};
            {
                std::lock_guard<std::mutex> lk(robot.imu_ref_mutex_);
                for (int k = 0; k < 4; k++) {
                    raw[k] = mux ? mux->imu_array[k].GetNormalizedQuaternion() : imujoints::Quat{1, 0, 0, 0};
                    al[k] = robot.imu_ref_set_ ? imujoints::Aligned(raw[k], robot.imu_ref_[k], robot.kImuMount[k]) : imujoints::Quat{1, 0, 0, 0};
                }
            }
            out << std::setprecision(6);
            for (auto& q : raw) for (double v : q) out << "," << v;
            for (auto& q : al) for (double v : q) out << "," << v;
            out << "," << s.imu_packet_ms;
            for (int k = 0; k < 4; k++) out << "," << (mux ? int(mux->imu_array[k].GetCalibration()) : 0);
            out << "\n";
        }
    });
    if (robot.Start(false) != 0) { run = false; logger.join(); return 1; }
    const mycobot::Angles home = {0, 0, 0, 0, 0, 0};
    auto go = [&](const mycobot::Angles& p, const char* what) {
        step = step + 1;
        robot.SendAngleCommand(p, 10);
        if (!WaitAt(robot, p, 30.0)) std::cout << "    timeout reaching " << what << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(2));
    };
    std::cout << "going to 0 (speed 10). KEEP CLEAR OF THE ARM" << std::endl;
    go(home, "0");
    robot.TareImusFromEncoders();
    std::this_thread::sleep_for(std::chrono::seconds(2));
    phase = 1;
    std::cout << "\n=== phase 1: each joint J1..J5 to +30 and -30, twice ===" << std::endl;
    for (int j = 0; j < 5; j++) {
        std::cout << "  J" << j + 1 << std::endl;
        for (int r = 0; r < 2; r++) {
            mycobot::Angles p = home; p[j] = 30.0; go(p, "+30"); go(home, "0");
            p[j] = -30.0; go(p, "-30"); go(home, "0");
        }
    }
    phase = 2;
    std::cout << "\n=== phase 2: combined poses ===" << std::endl;
    static const mycobot::Angles poses[] = {
        {0, 30, 0, 0, 0, 0}, {0, 30, 0, 0, 30, 0}, {0, 30, 0, 0, -30, 0}, {0, 30, 0, 0, 0, 0},
        {30, 30, 0, 0, 0, 0}, {-30, 30, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0},
        {0, 0, 30, 0, 0, 0}, {0, 0, 30, 0, 30, 0}, {0, 0, 30, 30, 30, 0}, {30, 20, -30, 30, -30, 0},
        {-30, -15, 20, -25, 35, 0}, {0, 0, 0, 0, 0, 0}};
    for (const auto& p : poses) go(p, "pose");
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
