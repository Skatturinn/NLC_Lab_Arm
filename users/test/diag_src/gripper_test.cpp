// gripper_test.cpp : RobotInterface (arm only, no motion) + claw: init at Start, then open / close / open, 3 s each.
#include <chrono>
#include <cstdio>
#include <thread>
#include "RobotInterface.hpp"
int main() {
    RobotInterface robot;
    RobotInterface::StartOptions o; o.imus = false; o.base = false; o.calibrate_imus = false;
    if (robot.Start(o) != 0) return 1;
    for (int v : {100, 20, 100}) {
        std::printf("claw -> %d (%s)\n", v, v == 100 ? "open" : "closed"); std::fflush(stdout);
        robot.SetGripper(v);
        std::this_thread::sleep_for(std::chrono::seconds(3));
    }
    robot.Stop();
    return 0;
}
