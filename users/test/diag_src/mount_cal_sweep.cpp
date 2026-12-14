// mount_cal_sweep.cpp OUT.csv : IMU mounting calibration poses (PROPOSAL, users/test). Fit with tools/mount_fit.py.
// Start(false), go to 0, then 22 poses chosen so gravity points in different directions in each IMU's own frame:
//   ARM     J2 -40..40, J1 +-45      FOREARM J3 -45..45 (J2 = 0, little load), J2/J3 combined
//   WRIST   J4 +-45 with J5 -45/0/45, J5 +-45, one J3/J4/J5 combination
// Each pose: from 0 at speed 10, hold 3 s, back to 0, hold 2 s (always approached from 0: same backlash side).
// The whole list runs twice (second pass in reverse order) so mount_fit.py can test on poses it did not fit.
// Logs at 100 Hz: encoders, each IMU's raw quaternion, aligned quaternion and gyro (firmware 2026-12-13).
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
    for (const char* n : names) for (const char* c : {"x", "y", "z"}) out << ",gyro_" << n << "_" << c;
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
            for (int k = 0; k < 4; k++) { auto g = mux ? mux->imu_array[k].GetGyro() : std::array<double, 3>{0, 0, 0}; for (double v : g) out << "," << v; }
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
    static const std::vector<mycobot::Angles> poses = {
        {0, -40, 0, 0, 0, 0}, {0, -20, 0, 0, 0, 0}, {0, 20, 0, 0, 0, 0}, {0, 40, 0, 0, 0, 0},     // ARM
        {45, 0, 0, 0, 0, 0}, {-45, 0, 0, 0, 0, 0}, {45, 30, 0, 0, 0, 0},
        {0, 0, -45, 0, 0, 0}, {0, 0, -25, 0, 0, 0}, {0, 0, 25, 0, 0, 0}, {0, 0, 45, 0, 0, 0},     // FOREARM
        {0, 20, -40, 0, 0, 0}, {0, -20, 40, 0, 0, 0},
        {0, 0, 0, 45, 0, 0}, {0, 0, 0, -45, 0, 0}, {0, 0, 0, 45, 45, 0}, {0, 0, 0, 45, -45, 0},  // WRIST
        {0, 0, 0, -45, 45, 0}, {0, 0, 0, -45, -45, 0}, {0, 0, 0, 0, 45, 0}, {0, 0, 0, 0, -45, 0},
        {0, 0, 30, 15, 45, 0}};
    for (int pass = 1; pass <= 2; pass++) {
        phase = pass;
        std::cout << "\n=== pass " << pass << " of 2: " << poses.size() << " poses ===" << std::endl;
        for (size_t i = 0; i < poses.size(); i++) {
            const auto& p = poses[pass == 1 ? i : poses.size() - 1 - i];
            std::cout << "  pose " << i + 1 << ": " << p[0] << " " << p[1] << " " << p[2] << " " << p[3] << " " << p[4] << std::endl;
            step = step + 1; robot.SendAngleCommand(p, 10);
            if (!WaitAt(robot, p, 30.0)) std::cout << "    timeout reaching pose" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(3));
            step = step + 1; robot.SendAngleCommand(home, 10);
            if (!WaitAt(robot, home, 30.0)) std::cout << "    timeout returning to 0" << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
