// read_state.cpp : prints encoders, EKF link / motor angles for a few seconds (no motion commanded).
#include <chrono>
#include <cstdio>
#include <thread>
#include "RobotInterface.hpp"
int main() {
    RobotInterface robot;
    RobotInterface::StartOptions o; o.imus = true; o.base = false; o.calibrate_imus = false;
    if (robot.Start(o) != 0) return 1;
    for (int i = 0; i < 4; ++i) {
        const RobotState s = robot.GetState();
        std::printf("enc  "); for (double v : s.raw_encoders) std::printf("%7.2f", v);
        std::printf(" | motor "); for (double v : s.motor_angles) std::printf("%7.2f", v);
        std::printf(" | link "); for (double v : s.ukf_angles) std::printf("%7.2f", v);
        std::printf(" | cmd_active %d\n", s.cmd_active);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    robot.Stop();
    return 0;
}
