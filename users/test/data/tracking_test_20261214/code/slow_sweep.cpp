// slow_sweep.cpp : torque ripple / slow-motion test. One joint at a time, the setpoint is streamed as a slow ramp
// (default 2 deg/s, a new setpoint every 50 ms, servo speed 10) from -R to +R and back, the other joints at 0.
// Logs setpoint, encoder, EKF link and motor angles, IMU-only angle and speeds at 50 Hz, so the error can be
// plotted against the setpoint angle (tools/plot_ripple.py).
// Usage: slow_sweep [--rate DEG_S] [--range DEG] [--joints 12345] [--out logs/slow_sweep.csv]
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include "RobotInterface.hpp"

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop = true; }

int main(int argc, char** argv) {
    double rate = 2.0, range = 30.0; std::string joints = "12345", out = "logs/slow_sweep.csv";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--rate") rate = std::stod(argv[++i]); else if (a == "--range") range = std::stod(argv[++i]);
        else if (a == "--joints") joints = argv[++i]; else if (a == "--out") out = argv[++i];
        else { std::cerr << "unknown argument " << a << "\n"; return 1; }
    }
    std::signal(SIGINT, on_sigint);
    RobotInterface robot;
    if (robot.Start(false) != 0) { std::cerr << "Start failed\n"; return 1; }
    for (int j = 0; j < 6; ++j)
        if (std::abs(robot.GetState().raw_encoders[j]) > 2.0) { std::cerr << "Arm not at home, aborting\n"; robot.Stop(); return 1; }

    std::ofstream log(out);
    log << "t,joint,dir,set";
    for (const char* g : {"enc", "link", "motor", "vel"}) for (int j = 1; j <= 6; ++j) log << "," << g << j;
    for (int j = 1; j <= 5; ++j) log << ",imu" << j;
    for (int j = 1; j <= 5; ++j) log << ",gyro" << j;
    log << "\n" << std::fixed << std::setprecision(4);
    const auto t0 = std::chrono::steady_clock::now();
    auto now_s = [&]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };

    auto write = [&](int joint, int dir, double set) {
        const RobotState s = robot.GetState();
        log << now_s() << "," << joint << "," << dir << "," << set;
        for (const auto* v : {&s.raw_encoders, &s.ukf_angles, &s.motor_angles, &s.joint_velocities}) for (double x : *v) log << "," << x;
        for (double x : s.imu_joint_angles) log << "," << x;
        for (double x : s.gyro_joint_speeds) log << "," << x;
        log << "\n";
    };
    // move (speed 10) and hold, logging
    auto go = [&](const mycobot::Angles& a, int joint, double hold_s) {
        robot.SendAngleCommand(a, 10);
        const double ts = now_s();
        auto next = std::chrono::steady_clock::now();
        bool there = false; double t_there = 0;
        while (!g_stop) {
            next += std::chrono::milliseconds(20); std::this_thread::sleep_until(next);
            write(joint, 0, a[joint - 1]);
            const RobotState s = robot.GetState();
            double e = 0; for (int j = 0; j < 6; ++j) e = std::max(e, std::abs(s.raw_encoders[j] - a[j]));
            if (!there && e < 1.0) { there = true; t_there = now_s(); }
            if ((there && now_s() - t_there > hold_s) || now_s() - ts > 20) break;
        }
    };
    for (char jc : joints) {
        const int joint = jc - '0';
        if (joint < 1 || joint > 6 || g_stop) continue;
        std::cout << "J" << joint << ": to " << -range << " deg" << std::endl;
        mycobot::Angles a{0, 0, 0, 0, 0, 0};
        a[joint - 1] = -range; go(a, joint, 2.0);
        for (int dir : {+1, -1}) {  // ramp up, then down
            std::cout << "J" << joint << ": ramp " << (dir > 0 ? "up" : "down") << " at " << rate << " deg/s" << std::endl;
            const double start = -dir * range, ts = now_s();
            auto next = std::chrono::steady_clock::now();
            double set = start; int k = 0;
            while (!g_stop && dir * set < range) {
                next += std::chrono::milliseconds(20); std::this_thread::sleep_until(next);
                set = start + dir * rate * (now_s() - ts);
                if (dir * set > range) set = dir * range;
                if (k++ % 5 == 0) { a[joint - 1] = set; robot.SendAngleCommand(a, 10); }  // new setpoint every 100 ms
                write(joint, dir, set);
            }
            a[joint - 1] = dir * range; go(a, joint, 2.0);
        }
        a[joint - 1] = 0; go(a, joint, 1.0);
    }
    mycobot::Angles home{0, 0, 0, 0, 0, 0};
    robot.SendAngleCommand(home, 10);
    std::this_thread::sleep_for(std::chrono::seconds(4));
    robot.Stop();
    std::cout << "log: " << out << std::endl;
    return 0;
}
