// calibrate_imus.cpp : PROPOSED RobotInterface (2026-12-13). Start without calibration, go home, run CalibrateImus()
// (12 poses at speed 10, repeated until the gyros and the arm/wrist/forearm accelerometers reach level 3), which
// asks the ESP32 to save the offsets (restored at every ESP32 boot from then on) and tares. Ends at home.
#include <iostream>
#include <thread>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "RobotInterface.hpp"

int main() {
    RobotInterface robot;
    if (robot.Start(false) != 0) return 1;
    std::cout << "going to 0 (speed 10). KEEP CLEAR OF THE ARM" << std::endl;
    robot.CalibrateImus(10);
    std::this_thread::sleep_for(std::chrono::seconds(2));
    robot.Stop();
    std::cout << "done" << std::endl;
    return 0;
}
