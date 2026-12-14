// filters_live.cpp : ArmKF vs FK-quaternion EKF vs UKF, LIVE, side by side on the same sensor readings.
//   ./build/filters_live --move logs/filters_live.csv      (arm loops the demo poses at speed 10; Ctrl-C = home)
//   ./build/filters_live --move --blind 5 logs/blind.csv    (*_drop filters: encoders only for the first 5 s)
// The arm runs the proposal RobotInterface as usual. A separate 200 Hz thread reads the same encoders (with the
// time GetAngles returned them) and the same ESP32 packets, and feeds six filters:
//   *_full : every encoder reading                    (what the display would show)
//   *_drop : NO encoders for 3 s out of every 12 s    (score: estimate vs the real encoders it did not get)
// ArmKF = current filter (IMU joint angles + offsets); EKF/UKF = FkQuatFilter.hpp. Each with the gyro joint speeds,
// plus ArmKF and EKF without the gyro (dropout copies only).
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <atomic>
#include <thread>
#include <csignal>
#include <cmath>
#include <string>
#include <mutex>
#include <vector>
#include <map>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#define private public   // diag only: encoder timestamp, raw quaternions, tare references
#include "RobotInterface.hpp"
#include "ArmKF.hpp"  // comparison only (RobotInterface now runs ArmEstimator)
#undef private
#include "FkQuatFilter.hpp"

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop = true; }
static bool Near(const RobotState& s, const mycobot::Angles& target, double tol) {
    for (int i = 0; i < 6; i++) if (std::fabs(s.raw_encoders[i] - target[i]) > tol) return false;
    return true;
}

int main(int argc, char** argv) {
    bool move = false; std::string csv = "logs/filters_live.csv";
    double blind = 0;  // --blind S: the *_drop filters get encoders only for the first S seconds, then never
    for (int i = 1; i < argc; i++) { std::string a = argv[i]; if (a == "--move") move = true; else if (a == "--blind" && i + 1 < argc) blind = std::stod(argv[++i]); else csv = a; }
    std::signal(SIGINT, on_sigint);
    const double kPeriod = 12.0, kDrop = 3.0, kImuLag = 0.031, kGyroLag = 0.015;

    RobotInterface robot;
    if (robot.Start(false) != 0) { std::cerr << "Start failed" << std::endl; return 1; }
    while (!robot.imu_ref_set_) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    imujoints::Quat ref[sensor::NUM_IMUS];
    { std::lock_guard<std::mutex> l(robot.imu_ref_mutex_); for (int k = 0; k < sensor::NUM_IMUS; k++) ref[k] = robot.imu_ref_[k]; }

    static const mycobot::Angles poses[] = {
        {0, 0, 0, 0, 0, 0},  {30, 0, 0, 0, 0, 0},    {-30, 0, 0, 0, 0, 0},  {0, 20, 0, 0, 0, 0},
        {0, 0, 25, 0, 0, 0}, {0, 0, -25, 0, 0, 0},   {0, 0, 0, -40, 0, 0},  {0, 0, 0, 0, 45, 0},
        {30, 10, -10, 20, -30, 0}, {-30, -15, 20, -25, 35, 0}, {0, 0, 0, 0, 0, 0}};
    std::thread mover;
    if (move) mover = std::thread([&] {
        while (!g_stop) for (int k = 0; k < (int)(sizeof(poses) / sizeof(poses[0])) && !g_stop; k++) {
            robot.SendAngleCommand(poses[k], 10);
            auto t0 = std::chrono::steady_clock::now();
            while (!g_stop && !Near(robot.GetState(), poses[k], 1.5) && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(20))
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            for (int h = 0; h < 40 && !g_stop; h++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    });

    // ArmKF: 0 full+gyro, 1 drop+gyro, 2 drop no gyro.  FK: 0 EKF full+gyro, 1 EKF drop+gyro, 2 UKF full+gyro,
    // 3 UKF drop+gyro, 4 EKF drop no gyro
    ArmKF akf[3];
    fkq::FKFilter fk[5];
    fk[2].mode = fk[3].mode = fkq::FKFilter::UKF;
    const bool akf_drop[3] = {false, true, true}, akf_gyro[3] = {true, true, false};
    const bool fk_drop[5] = {false, true, false, true, true}, fk_gyro[5] = {true, true, true, true, false};
    const char* names[8] = {"armkf_full", "armkf_drop", "armkfnogyro_drop", "ekf_full", "ekf_drop", "ukf_full", "ukf_drop", "ekfnogyro_drop"};

    std::ofstream log(csv);
    log << "t_s,drop";
    for (int j = 1; j <= 6; j++) log << ",enc" << j;
    for (auto n : names) for (int j = 1; j <= 5; j++) log << "," << n << j;     // motor-side angle (vs encoders)
    for (int j = 1; j <= 5; j++) log << ",ekf_link" << j;                       // EKF link angle (IMU-corrected)
    for (auto n : {"psi_a", "psi_f", "psi_w", "b2", "b3", "b4", "c_a", "c_f", "c_w", "s2", "s3", "s4"}) log << ",ekf_" << n;
    for (int j = 1; j <= 5; j++) log << ",robot_kf" << j;
    log << ",imu_age_ms,enc_age_ms\n";
    log << std::fixed << std::setprecision(4);

    const auto t_start = std::chrono::steady_clock::now();
    auto last = t_start, last_enc_time = std::chrono::steady_clock::time_point{};
    uint32_t last_pkt = robot.imu_mux_->imu_array[0].GetTimestamp();
    bool init = false;
    double imu_age = 0, enc_age = 0;
    long it = 0;
    auto next = t_start;
    while (!g_stop) {
        next += std::chrono::milliseconds(5);
        std::this_thread::sleep_until(next);
        const auto now = std::chrono::steady_clock::now();
        const double t = std::chrono::duration<double>(now - t_start).count();
        const double now_s = std::chrono::duration<double>(now.time_since_epoch()).count();
        const bool drop = blind > 0 ? t > blind : (std::fmod(t, kPeriod) >= kPeriod - kDrop && t > kPeriod);

        mycobot::Angles enc; std::chrono::steady_clock::time_point et;
        { std::lock_guard<std::mutex> l(robot.encoder_mutex_); enc = robot.latest_encoders_; et = robot.latest_encoders_time_; }
        const bool new_enc = et != last_enc_time && et.time_since_epoch().count() != 0;
        if (!init) {
            if (!new_enc) continue;
            std::array<double, 6> e0; for (int j = 0; j < 6; j++) e0[j] = enc[j];
            for (auto& a : akf) a.InitState(e0);
            for (auto& f : fk) f.Init(enc.data());
            init = true; last = now;
        }
        const double dt = std::chrono::duration<double>(now - last).count(); last = now;
        for (auto& a : akf) a.Predict(dt);
        for (auto& f : fk) f.Predict(dt);
        if (new_enc) {
            last_enc_time = et;
            enc_age = std::chrono::duration<double>(now - et).count();
            std::array<double, 6> e; for (int j = 0; j < 6; j++) e[j] = enc[j];
            for (int a = 0; a < 3; a++) if (!drop || !akf_drop[a]) akf[a].UpdateEncoders(e, enc_age);
            for (int f = 0; f < 5; f++) if (!drop || !fk_drop[f]) fk[f].UpdateEncoders(enc.data(), enc_age);
        }
        const uint32_t pkt = robot.imu_mux_->imu_array[0].GetTimestamp();
        bool any_missing = false;
        for (int k = 0; k < sensor::NUM_IMUS; k++) any_missing |= robot.imu_mux_->imu_array[k].IsMissing();
        if (pkt != last_pkt && !any_missing) {
            last_pkt = pkt;
            const double taken = robot.imu_mux_->PacketTime(pkt);
            imu_age = std::max(0.0, now_s - (taken - kImuLag));
            const double gage = std::max(0.0, now_s - (taken - kGyroLag));
            imujoints::Quat al[sensor::NUM_IMUS];
            imujoints::Vec3 g[sensor::NUM_IMUS];
            for (int k = 0; k < sensor::NUM_IMUS; k++) {
                al[k] = imujoints::Aligned(robot.imu_mux_->imu_array[k].GetNormalizedQuaternion(), ref[k], robot.kImuMount[k]);
                auto v = robot.imu_mux_->imu_array[k].GetGyro(); g[k] = {v[0], v[1], v[2]};
            }
            // ArmKF: IMU joint angles + gyro joint speeds (as RobotInterface)
            const auto deg = imujoints::JointsFromImus(al[2], al[0], al[3], al[1]);
            const std::array<bool, 5> use{true, true, true, true, true};
            auto rates = [&](const double* e) { return imujoints::JointRatesFromGyros(e, robot.kImuMount[2], robot.kImuMount[0],
                                                     robot.kImuMount[3], robot.kImuMount[1], g[2], g[0], g[3], g[1]); };
            for (int ai = 0; ai < 3; ai++) {
                auto& a = akf[ai];
                a.UpdateImuAngles(deg, use, imu_age);
                if (!akf_gyro[ai]) continue;
                const auto fa = a.GetFilteredAngles(); const double e[6] = {fa[0], fa[1], fa[2], fa[3], fa[4], fa[5]};
                const auto rate = imujoints::JointRatesFromGyros(e, robot.kImuMount[2], robot.kImuMount[0], robot.kImuMount[3],
                                                                 robot.kImuMount[1], g[2], g[0], g[3], g[1]);
                a.UpdateGyroRates(rate, use, gage);
            }
            // EKF / UKF: each IMU's orientation relative to the base IMU
            const imujoints::Quat qb = imujoints::Conj(al[2]);
            const imujoints::Quat qm[3] = {imujoints::Mul(qb, al[0]), imujoints::Mul(qb, al[3]), imujoints::Mul(qb, al[1])};
            for (int fi = 0; fi < 5; fi++) {
                auto& f = fk[fi];
                for (int k = 0; k < 3; k++) f.UpdateImu(k, qm[k], imu_age);
                if (fk_gyro[fi]) { double th[6]; for (int j = 0; j < 6; j++) th[j] = f.x(j); f.UpdateGyroRates(rates(th), gage); }
            }
        }
        if (++it % 2) continue;  // log at 100 Hz
        const RobotState s = robot.GetState();
        log << t << "," << int(drop);
        for (int j = 0; j < 6; j++) log << "," << enc[j];
        for (int a = 0; a < 3; a++) { auto th = akf[a].GetFilteredAngles(); for (int j = 0; j < 5; j++) log << "," << th[j]; }
        for (int f = 0; f < 5; f++) for (int j = 0; j < 5; j++) log << "," << fk[f].Motor(j);
        for (int j = 0; j < 5; j++) log << "," << fk[0].x(j);
        for (int i = 12; i < 21; i++) log << "," << fk[0].x(i);
        for (int j = 0; j < 3; j++) log << "," << fk[0].s[j];
        for (int j = 0; j < 5; j++) log << "," << s.ukf_angles[j];
        log << "," << imu_age * 1000 << "," << enc_age * 1000 << "\n";
        if (it % 200 == 0) {
            std::cout << std::fixed << std::setprecision(2) << "t " << t << (drop ? "  ENCODER DROPOUT" : "                 ")
                      << "  drop error J1..J5  ArmKF";
            auto th = akf[1].GetFilteredAngles();
            for (int j = 0; j < 5; j++) std::cout << " " << std::setw(6) << th[j] - enc[j];
            std::cout << "  EKF"; for (int j = 0; j < 5; j++) std::cout << " " << std::setw(6) << fk[1].Motor(j) - enc[j];
            std::cout << "  | imu age " << imu_age * 1000 << " ms" << std::endl;
        }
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
}
