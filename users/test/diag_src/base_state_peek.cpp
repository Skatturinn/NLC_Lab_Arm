// base_state_peek.cpp : RobotInterface (IMUs + base, arm off), prints the base estimate 10x over 3 s. No motion.
#include <chrono>
#include <cstdio>
#include <thread>
#include "RobotInterface.hpp"
int main() {
    RobotInterface robot;
    RobotInterface::StartOptions o; o.arm = false; o.imus = true; o.base = true;
    if (robot.Start(o) != 0) return 1;
    for (int i = 0; i < 10; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const RobotState s = robot.GetState();
        std::printf("valid %d | yaw rate %+.4f dps | accel %+.4f | heading %+.4f | roll %+.2f pitch %+.2f | accel bias %+.4f gyro bias %+.4f | still %d\n",
                    s.base_state_valid, s.base_yaw_rate_dps, s.base_accel, s.base_heading_deg, s.base_roll_deg, s.base_pitch_deg,
                    s.base_accel_bias, s.base_gyro_bias_dps, s.base_still);
    }
    robot.Stop();
    return 0;
}
