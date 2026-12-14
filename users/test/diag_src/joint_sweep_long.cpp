// joint_sweep_long.cpp OUT.csv : PROPOSED RobotInterface (proposal_headers/). For the IMU delay fit.
// Start(false) (no calibration sweep: tare where the arm is, the saved ESP32 calibration is loaded at boot),
// go to 0, then for each joint J1..J6 and each speed (5, then 10): 5 x (0 -> +30 -> 0), 1 s still between moves.
// Speeds stay at 10 or below (slow moves only). Logs at 100 Hz with each reading's own time:
//   enc_t  [ms] when GetAngles returned the encoders     imu_t [ms] ESP32 packet time on the Jetson clock
// (both from t0 = program start), so IMU and encoder can be plotted on one time axis.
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
    std::ofstream out(argc > 1 ? argv[1] : "logs/joint_sweep.csv");
    out << "t_ms,phase,joint,speed,rep,enc_t_ms,imu_t_ms";
    for (int j = 1; j <= 6; j++) out << ",enc" << j;
    for (int j = 1; j <= 5; j++) out << ",imu" << j;
    for (int j = 1; j <= 6; j++) out << ",kf" << j;
    for (int j = 1; j <= 6; j++) out << ",vel" << j;
    for (int j = 1; j <= 5; j++) out << ",off" << j;
    out << ",esp_ms";
    for (const char* n : {"arm", "wrist", "base", "fore"}) out << ",cal_" << n;
    out << "\n";
    RobotInterface robot;
    std::atomic<bool> run{true}; std::atomic<int> phase{0}, joint{0}, speed{0}, rep{0};   // phase 0 Start(), 1 sweeps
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
                << "," << phase << "," << joint << "," << speed << "," << rep << "," << enc_t << "," << imu_t << std::setprecision(4);
            for (double v : s.raw_encoders) out << "," << v;
            for (double v : s.imu_joint_angles) out << "," << v;
            for (double v : s.ukf_angles) out << "," << v;
            for (double v : s.joint_velocities) out << "," << v;
            for (double v : s.imu_offsets) out << "," << v;
            out << "," << s.imu_packet_ms;
            for (int k = 0; k < sensor::NUM_IMUS; k++) out << "," << (mux ? int(mux->imu_array[k].GetCalibration()) : 0);
            out << "\n";
        }
    });
    if (robot.Start(false) != 0) { run = false; logger.join(); return 1; }
    const mycobot::Angles home = {0, 0, 0, 0, 0, 0};
    std::cout << "going to 0 (speed 10). KEEP CLEAR OF THE ARM" << std::endl;
    robot.SendAngleCommand(home, 10);
    if (!WaitAt(robot, home, 30.0)) std::cout << "  timeout reaching 0" << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(2));
    phase = 1;
    std::cout << "\n=== 30 deg sweeps: each joint, speeds 5 and 10, 5 times each ===" << std::endl;
    for (int j = 0; j < 6; j++) {
        joint = j + 1;
        for (int sp : {5, 10}) {
            speed = sp;
            std::cout << "  J" << j + 1 << " speed " << sp << ": 5 x (0 -> 30 -> 0)" << std::endl;
            for (int r = 0; r < 5; r++) {
                rep = r + 1;
                mycobot::Angles p = home; p[j] = 30.0;
                robot.SendAngleCommand(p, sp);
                if (!WaitAt(robot, p, 30.0)) std::cout << "    timeout reaching +30" << std::endl;
                std::this_thread::sleep_for(std::chrono::seconds(1));
                robot.SendAngleCommand(home, sp);
                if (!WaitAt(robot, home, 30.0)) std::cout << "    timeout returning to 0" << std::endl;
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
    }
    joint = 0;
    run = false; logger.join(); robot.Stop();
    std::cout << "done" << std::endl;
}
