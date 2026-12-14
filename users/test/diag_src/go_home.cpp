// go_home.cpp : RobotInterface Start (arm only) + Home(speed 10), then stop.
#include <cstdio>
#include "RobotInterface.hpp"
int main() {
    RobotInterface robot;
    RobotInterface::StartOptions o; o.imus = false; o.base = false; o.calibrate_imus = false;
    if (robot.Start(o) != 0) return 1;
    const bool ok = robot.Home(10);
    robot.Stop();
    std::printf(ok ? "at home\n" : "home NOT reached\n");
    return ok ? 0 : 1;
}
