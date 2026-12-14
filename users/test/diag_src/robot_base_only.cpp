// robot_base_only.cpp : RobotInterface started with the mobile base only (arm and IMUs off).
// Cart stays still: only BRAKE and COAST (speed 0) are sent. Checks the base fields of GetState().
#include <chrono>
#include <cstdio>
#include <thread>
#include "RobotInterface.hpp"
int main() {
    RobotInterface robot;
    RobotInterface::StartOptions o;
    o.arm = false; o.imus = false; o.base = true;
    if (robot.Start(o) != 0) { std::printf("Start failed\n"); return 1; }
    if (!robot.BaseConnected()) { std::printf("base not connected\n"); return 1; }
    auto show = [&](const char* what) {
        const RobotState s = robot.GetState();
        std::printf("%-22s connected %d | counts %d %d %d %d | pwm %d/%d | status 0x%02x | packets %ld lost %ld\n", what,
                    s.base_connected, s.base_counts[0], s.base_counts[1], s.base_counts[2], s.base_counts[3],
                    s.base_pwm_left, s.base_pwm_right, s.base_status, s.base_packets, s.base_lost);
        return s;
    };
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const RobotState a = show("after Start (brake)");
    robot.SendBaseCommand(0, 0);  // coast, speed 0
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const RobotState b = show("coast, speed 0");
    robot.BaseBrake();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const RobotState c = show("brake again");
    robot.Stop();
    const bool ok = a.base_connected && (a.base_status & 0x02) && b.base_status == 0 && (c.base_status & 0x02) &&
                    c.base_pwm_left == 0 && c.base_counts == a.base_counts && c.base_lost == 0;
    std::printf("%s\n", ok ? "PASS: RobotInterface base thread sends commands and reads telemetry (cart still)" : "FAIL");
    return ok ? 0 : 1;
}
