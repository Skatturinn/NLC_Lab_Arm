// demo_live.cpp : live demo of the PROPOSED RobotInterface (users/test/proposal_headers, 2026-12-13).
// Shows, 5 times a second: per joint the encoder, the Kalman filter estimate and the IMU angle, the learned IMU
// offsets and IMU status, and the end-effector position (forward kinematics, myCobot 280 DH) from the filter
// and from the encoders alone.
//
//   ./build/demo_live            arm stays where it is (move it with other tools / watch it hold)
//   ./build/demo_live --move     also loops slowly (speed 10) through safe poses; Ctrl-C = go home and stop
//   add a file name to log every update as CSV:  ./build/demo_live --move logs/demo.csv
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <atomic>
#include <thread>
#include <csignal>
#include <cmath>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <mutex>
#include <vector>
#include <map>
#define private public   // read the raw IMU quaternions for the log (diag only)
#include "RobotInterface.hpp"
#undef private

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop = true; }

static Eigen::Vector3d FkPos(const mycobot::Angles& a) {
    Eigen::Matrix<double, 6, 1> q;
    for (int i = 0; i < 6; i++) q(i) = a[i];
    return ForwardKinematics(q).block<3, 1>(0, 3);
}

static bool Near(const RobotState& s, const mycobot::Angles& target, double tol) {
    for (int i = 0; i < 6; i++) if (std::fabs(s.raw_encoders[i] - target[i]) > tol) return false;
    return true;
}

int main(int argc, char** argv) {
    bool move = false, gyro = true; std::string csv;
    for (int i = 1; i < argc; i++) { std::string a = argv[i]; if (a == "--move") move = true; else if (a == "--no-gyro") gyro = false; else csv = a; }
    std::signal(SIGINT, on_sigint);

    RobotInterface robot;
    robot.use_gyro_speed = gyro;
    if (robot.Start(false) != 0) { std::cerr << "Start failed (arm or IMU port missing?)" << std::endl; return 1; }

    std::ofstream log;
    if (!csv.empty()) {
        log.open(csv);
        log << "t_s";
        for (int j = 1; j <= 6; j++) log << ",enc" << j;
        for (int j = 1; j <= 6; j++) log << ",kf" << j;      // EKF link angle theta (forward kinematics uses this)
        for (int j = 1; j <= 6; j++) log << ",motor" << j;   // EKF motor side theta - s*b/2 (should match the encoder)
        for (int j = 1; j <= 5; j++) log << ",imu" << j;     // J1..J5 from the IMUs alone (display only)
        for (const char* n : {"arm", "fore", "wrist"}) log << ",psi_" << n;   // IMU heading drift [deg]
        for (const char* n : {"arm", "fore", "wrist"}) log << ",c_" << n;     // IMU tilt error [deg]
        for (int j = 2; j <= 4; j++) log << ",b" << j;                        // backlash width [deg]
        for (const char* n : {"arm", "fore", "wrist"}) log << ",rej_" << n;   // IMU rejected by the gate this packet
        for (int j = 1; j <= 6; j++) log << ",vel" << j;     // filter joint speed [deg/s]
        for (int j = 1; j <= 5; j++) log << ",gyro" << j;    // gyro joint speed [deg/s]
        log << ",gyro_on,esp_ms";
        for (const char* n : {"arm", "wrist", "base", "fore"}) for (const char* c : {"w", "x", "y", "z"}) log << ",raw_" << n << "_" << c;
        log << ",x_mm,y_mm,z_mm,x_enc_mm,y_enc_mm,z_enc_mm\n";
    }

    // Slow demo motion in its own thread: safe poses (all within +-45 deg), speed 10, 2 s holds.
    static const mycobot::Angles poses[] = {
        {0, 0, 0, 0, 0, 0},  {30, 0, 0, 0, 0, 0},    {-30, 0, 0, 0, 0, 0},  {0, 20, 0, 0, 0, 0},
        {0, 0, 25, 0, 0, 0}, {0, 0, -25, 0, 0, 0},   {0, 0, 0, -40, 0, 0},  {0, 0, 0, 0, 45, 0},
        {30, 10, -10, 20, -30, 0}, {-30, -15, 20, -25, 35, 0}, {0, 0, 0, 0, 0, 0}};
    std::atomic<int> pose_idx{-1};
    std::thread mover;
    if (move) {
        mover = std::thread([&] {
            while (!g_stop) {
                for (int k = 0; k < (int)(sizeof(poses) / sizeof(poses[0])) && !g_stop; k++) {
                    pose_idx = k;
                    robot.SendAngleCommand(poses[k], 10);
                    auto t0 = std::chrono::steady_clock::now();
                    while (!g_stop && !Near(robot.GetState(), poses[k], 1.5) &&
                           std::chrono::steady_clock::now() - t0 < std::chrono::seconds(20))
                        std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    for (int h = 0; h < 40 && !g_stop; h++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
            }
        });
    }

    const auto t_start = std::chrono::steady_clock::now();
    auto next = t_start;
    int frame = 0;
    std::cout << "\033[2J";
    while (!g_stop) {
        next += std::chrono::milliseconds(10);           // update the log at 100 Hz, the screen at 5 Hz
        std::this_thread::sleep_until(next);
        const RobotState s = robot.GetState();
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        const Eigen::Vector3d p = s.cartesian_pos * 1000.0;      // filter (m -> mm)
        const Eigen::Vector3d pe = FkPos(s.raw_encoders) * 1000.0;  // encoders only
        if (log.is_open()) {
            log << std::fixed << std::setprecision(3) << t;
            for (double v : s.raw_encoders) log << "," << v;
            for (double v : s.ukf_angles) log << "," << v;
            for (double v : s.motor_angles) log << "," << v;
            for (double v : s.imu_joint_angles) log << "," << v;
            for (double v : s.imu_heading_drift) log << "," << v;
            for (double v : s.imu_tilt_error) log << "," << v;
            for (double v : s.backlash) log << "," << v;
            for (bool v : s.imu_rejected) log << "," << (v ? 1 : 0);
            for (double v : s.joint_velocities) log << "," << v;
            for (double v : s.gyro_joint_speeds) log << "," << v;
            log << "," << (gyro ? 1 : 0) << "," << robot.imu_mux_->imu_array[0].GetTimestamp();
            for (int k = 0; k < sensor::NUM_IMUS; k++) { auto q = robot.imu_mux_->imu_array[k].GetNormalizedQuaternion(); log << std::setprecision(6); for (int c = 0; c < 4; c++) log << "," << q[c]; log << std::setprecision(3); }
            log << "," << p.x() << "," << p.y() << "," << p.z() << "," << pe.x() << "," << pe.y() << "," << pe.z() << "\n";
        }
        if (++frame % 20) continue;

        std::ostringstream o;
        o << "\033[H" << std::fixed << std::setprecision(2);
        o << "NLC Lab Arm - live joint angles and end-effector position (proposal filter" << (gyro ? " + gyro speed" : "") << ")   t = "
          << std::setprecision(1) << t << " s\033[K\n" << std::setprecision(2);
        o << (move ? "Demo motion ON (speed 10)  pose " + std::to_string(pose_idx.load() + 1) + "   Ctrl-C: go home and stop"
                   : "Arm not moved by this program   Ctrl-C: stop") << "\033[K\n\033[K\n";
        o << " joint   encoder  link (EKF)  motor (EKF)   IMU only   speed   gyro speed\033[K\n";
        for (int j = 0; j < 6; j++) {
            o << "  J" << j + 1 << "  " << std::setw(9) << s.raw_encoders[j] << " " << std::setw(10) << s.ukf_angles[j]
              << " " << std::setw(11) << s.motor_angles[j];
            if (j < 5) o << " " << std::setw(10) << s.imu_joint_angles[j] << " " << std::setw(7) << s.joint_velocities[j]
                         << " " << std::setw(11) << s.gyro_joint_speeds[j];
            else o << "          -  " << std::setw(7) << s.joint_velocities[j] << "           -";
            o << "\033[K\n";
        }
        o << "\033[K\n IMU (EKF)   heading drift   tilt error   status\033[K\n";
        const char* in[3] = {"ARM    ", "FOREARM", "WRIST  "};
        for (int k = 0; k < 3; k++) {
            const std::string st = s.imu_disagrees[k] ? "DISAGREES (needs re-tare)" : s.imu_rejected[k] ? "rejected this packet" : "used";
            o << "  " << in[k] << " " << std::setw(12) << s.imu_heading_drift[k] << " " << std::setw(12) << s.imu_tilt_error[k]
              << "   " << st << "\033[K\n";
        }
        o << "  backlash J2 / J3 / J4: " << s.backlash[0] << " / " << s.backlash[1] << " / " << s.backlash[2] << " deg\033[K\n";
        o << "\033[K\n end effector [mm]        X         Y         Z\033[K\n";
        o << "  EKF (link)     " << std::setw(9) << p.x() << " " << std::setw(9) << p.y() << " " << std::setw(9) << p.z() << "\033[K\n";
        o << "  encoders only  " << std::setw(9) << pe.x() << " " << std::setw(9) << pe.y() << " " << std::setw(9) << pe.z() << "\033[K\n";
        o << "  difference     " << std::setw(9) << (p - pe).norm() << " mm\033[K\n\033[K\n";
        const char* names[4] = {"ARM", "WRIST", "BASE", "FOREARM"};
        o << " IMUs: ";
        for (int k = 0; k < 4; k++) {
            o << names[k] << (s.imu_missing[k] ? " MISSING" : s.imu_needs_recalibration[k] ? " RESTARTED" : " ok");
            if (k < 3) o << " | ";
        }
        o << "\033[K\n" << (log.is_open() ? " logging to " + csv : std::string()) << "\033[K\n";
        std::cout << o.str() << std::flush;
    }

    std::cout << "\nstopping..." << std::endl;
    if (mover.joinable()) mover.join();
    if (move) {
        std::cout << "going home (speed 10)" << std::endl;
        const mycobot::Angles home{0, 0, 0, 0, 0, 0};
        robot.SendAngleCommand(home, 10);
        auto t0 = std::chrono::steady_clock::now();
        while (!Near(robot.GetState(), home, 1.5) && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(30))
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    robot.Stop();
    std::cout << "done" << std::endl;
    return 0;
}
