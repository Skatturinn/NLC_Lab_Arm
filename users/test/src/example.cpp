// example.cpp - move the arm to the zero position (all joints = 0 deg)
//
// Build & run (from your users/<name>/ folder):
//     make run FILE=example
//
// KEEP CLEAR OF THE ARM: it moves as soon as Start() finishes.

#include <iostream>
#include <iomanip>

#include "RobotInterface.hpp"

static void PrintAngles(const char* label, const mycobot::Angles& a) {
    std::cout << label << std::fixed << std::setprecision(1);
    for (double v : a) std::cout << std::setw(8) << v;
    std::cout << "  [deg]" << std::endl;
}

int main() {
    RobotInterface robot;

    // Finds the arm + IMU serial ports, powers the arm, starts the
    // 20 Hz encoder/command thread and the 100 Hz IMU/UKF thread.
    if (robot.Start() != 0) {
        std::cerr << "Failed to start RobotInterface (is the arm plugged in and powered?)\n";
        return 1;
    }

    PrintAngles("Start position: ", robot.GetState().raw_encoders);

    // Option A (simple): Home() sends {0,0,0,0,0,0} and waits up to 15 s until it arrives.
//    robot.Home();

    // Option B (manual) - same thing using the general command API:
    //   mycobot::Angles zero = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    //   robot.SendAngleCommand(zero, 30);   // speed 1-100
    //   std::this_thread::sleep_for(std::chrono::seconds(5));

    RobotState s = robot.GetState();
    PrintAngles("Final encoders: ", s.raw_encoders);
    PrintAngles("Final UKF est:  ", s.ukf_angles);
    std::cout << "End-effector xyz [m]: " << s.cartesian_pos.transpose() << std::endl;

    robot.Stop();   // also called automatically by the destructor
    return 0;
}
