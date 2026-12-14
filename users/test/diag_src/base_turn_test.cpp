// base_turn_test.cpp : turn in place left ~TARGET deg and back, through RobotInterface (IMUs + base, arm off).
// Checks that base::LEFT increases the estimated heading, how far the cart coasts after BRAKE, and the gyro /
// heading estimate while turning. SAFETY: stop if |heading| > 45 deg, a turn takes > 4 s, or Ctrl-C.
// Usage: base_turn_test [target_deg=20] [speed%=15]
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <thread>
#include "RobotInterface.hpp"
static volatile std::sig_atomic_t g_stop = 0;
int main(int argc, char** argv) {
    const double target = argc > 1 ? std::atof(argv[1]) : 20.0; const int speed = argc > 2 ? std::atoi(argv[2]) : 15;
    if (target > 40 || speed > 20) { std::printf("max 40 deg, 20 %%\n"); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    RobotInterface robot;
    RobotInterface::StartOptions o; o.arm = false; o.imus = true; o.base = true;
    if (robot.Start(o) != 0 || !robot.BaseConnected()) { std::printf("no base\n"); robot.Stop(); return 1; }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    std::ofstream log("/home/jetson/NLC_Lab_Arm/users/test/logs/base_turn_test.csv");
    log << "t,phase,heading_deg,yaw_rate_dps,x_mm,y_mm,q0,q1,pwm_l,pwm_r,still\n";
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    bool ok = true;
    auto sample = [&](int ph) {
        const RobotState s = robot.GetState();
        log << now() << "," << ph << "," << s.base_heading_deg << "," << s.base_yaw_rate_dps << "," << s.base_pos.x() * 1000 << ","
            << s.base_pos.y() * 1000 << "," << s.base_counts[0] << "," << s.base_counts[1] << "," << s.base_pwm_left << "," << s.base_pwm_right
            << "," << s.base_still << "\n";
        if (std::abs(s.base_heading_deg) > 45 || !s.base_connected || g_stop) ok = false;
        return s;
    };
    auto hold = [&](double sec, int ph) { const double te = now() + sec; while (ok && now() < te) { sample(ph); std::this_thread::sleep_for(std::chrono::milliseconds(10)); } };
    hold(1.5, 0);
    double coast = 3.0;
    for (int dir : {+1, -1}) {
        const double goal = dir > 0 ? target : 0.0, ts = now();
        robot.SendBaseCommand(dir > 0 ? base::LEFT : base::RIGHT, speed);
        double h_brake = 0;
        while (ok) {
            const RobotState s = sample(dir > 0 ? 1 : 3);
            if (dir * (goal - s.base_heading_deg) <= coast) { h_brake = s.base_heading_deg; break; }
            if (now() - ts > 4.0) { std::printf("SAFETY: turn took > 4 s (heading %.1f): wrong direction or not turning?\n", s.base_heading_deg); ok = false; }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        robot.BaseBrake();
        hold(1.5, dir > 0 ? 2 : 4);
        const double h_end = robot.GetState().base_heading_deg;
        std::printf("turn %-5s braked at %+6.1f deg, stopped at %+6.1f deg (goal %+5.1f, coast %.1f deg)\n", dir > 0 ? "left" : "right",
                    h_brake, h_end, goal, std::abs(h_end - h_brake));
        coast = std::max(1.0, std::abs(h_end - h_brake));
        if (!ok) break;
    }
    robot.BaseBrake(); hold(0.5, 5);
    const RobotState e = robot.GetState();
    std::printf("%s | end heading %+.1f deg, position (%.0f, %.0f) mm | log logs/base_turn_test.csv\n", ok ? "done" : "STOPPED",
                e.base_heading_deg, e.base_pos.x() * 1000, e.base_pos.y() * 1000);
    robot.Stop();
    return 0;
}
