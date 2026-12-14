// base_cycles_live.cpp : the back-and-forth test (1 wheel turn forward and back, N times) through RobotInterface
// with the base estimator running live (StartOptions: arm off, IMUs on, base on). Logs GetState() at 100 Hz to
// logs/base_cycles_live.csv: wheel position, the live estimate (position, heading, tilt, speed, accel, biases).
// SAFETY: brakes and ends past 1.6 wheel turns, a leg > 8 s, lost telemetry, or Ctrl-C.
// Usage: base_cycles_live [cycles=10] [speed%=12]
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <thread>
#include "RobotInterface.hpp"
static volatile std::sig_atomic_t g_stop = 0;
int main(int argc, char** argv) {
    const int cycles = argc > 1 ? std::atoi(argv[1]) : 10, speed = argc > 2 ? std::atoi(argv[2]) : 12;
    if (speed > 20) { std::printf("max 20%%\n"); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    RobotInterface robot;
    RobotInterface::StartOptions o;
    o.arm = false; o.imus = true; o.base = true;
    if (robot.Start(o) != 0 || !robot.BaseConnected()) { std::printf("start failed / no base\n"); robot.Stop(); return 1; }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    const double turn = base::kCountsPerWheelTurn * base::kMetersPerCount;  // 0.479 m
    auto wheel_m = [](const RobotState& s) {
        return (s.base_counts[base::kBackLeft] - s.base_counts[base::kBackRight]) / 2.0 * base::kMetersPerCount; };
    const double w0 = wheel_m(robot.GetState());
    std::ofstream log("/home/jetson/NLC_Lab_Arm/users/test/logs/base_cycles_live.csv");
    log << "t,leg,target_m,wheel_m,est_x,est_y,heading_deg,roll_deg,pitch_deg,speed,wheel_speed,accel,yaw_rate_dps,"
           "accel_bias,gyro_bias_dps,still,qw,qx,qy,qz,ee_x,ee_y,ee_z,pwm_l,pwm_r,valid\n" << std::fixed << std::setprecision(5);
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    int leg = 0; double target = 0; std::string why = "done";
    auto sample = [&]() -> bool {
        const RobotState s = robot.GetState();
        const double w = wheel_m(s) - w0;
        log << now() << "," << leg << "," << target << "," << w << "," << s.base_pos.x() << "," << s.base_pos.y() << ","
            << s.base_heading_deg << "," << s.base_roll_deg << "," << s.base_pitch_deg << "," << s.base_speed << ","
            << s.base_wheel_speed << "," << s.base_accel << "," << s.base_yaw_rate_dps << "," << s.base_accel_bias << ","
            << s.base_gyro_bias_dps << "," << s.base_still << "," << s.base_orientation.w() << "," << s.base_orientation.x() << ","
            << s.base_orientation.y() << "," << s.base_orientation.z() << "," << s.ee_world_pos.x() << "," << s.ee_world_pos.y()
            << "," << s.ee_world_pos.z() << "," << s.base_pwm_left << "," << s.base_pwm_right << "," << s.base_state_valid << "\n";
        if (std::abs(w) > 1.6 * turn) { why = "SAFETY: past 1.6 turns"; return false; }
        if (!s.base_connected) { why = "SAFETY: telemetry stopped"; return false; }
        return !g_stop;
    };
    auto hold = [&](double sec) { const double te = now() + sec; while (now() < te) { if (!sample()) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(10)); } return true; };
    bool ok = hold(2.0);
    double coast = 0.042;  // [m] measured in the first run
    for (int c = 0; ok && c < cycles; ++c) for (int dir : {+1, -1}) {
        if (!ok) break;
        ++leg; target = dir > 0 ? turn : 0.0;
        const double tl = now();
        robot.SendBaseCommand(dir > 0 ? base::FORWARD : base::REVERSE, speed);
        while (ok && dir * (target - (wheel_m(robot.GetState()) - w0)) > coast) {
            if (now() - tl > 8.0) { why = "SAFETY: leg > 8 s"; ok = false; break; }
            ok = sample(); std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        const double pb = wheel_m(robot.GetState()) - w0;
        robot.BaseBrake();
        ok = ok && hold(1.5);
        const RobotState s = robot.GetState();
        const double pe = wheel_m(s) - w0;
        coast = 0.5 * coast + 0.5 * std::max(0.0, dir * (pe - pb));
        std::printf("leg %2d %-7s wheels %+7.1f mm | estimate x %+7.1f y %+5.1f mm heading %+5.2f deg roll %+5.2f pitch %+5.2f\n",
                    leg, dir > 0 ? "forward" : "back", pe * 1000, s.base_pos.x() * 1000, s.base_pos.y() * 1000,
                    s.base_heading_deg, s.base_roll_deg, s.base_pitch_deg);
        std::fflush(stdout);
    }
    robot.BaseBrake(); hold(1.0);
    std::printf("%s | log: logs/base_cycles_live.csv\n", why.c_str());
    robot.Stop();
    return 0;
}
