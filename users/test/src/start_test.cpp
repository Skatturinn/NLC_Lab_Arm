// start_test.cpp - calls robot.Start() (which now runs the IMU calibration sweep) and checks the result.
//   * times Start()
//   * a watcher thread reports any step > 5 deg in one 10 ms sample of the ARM or WRIST IMU quaternion
//     (heading snaps; the tare at the end of Start() also shows up as one step)
//   * after Start(): 10 s with the arm still, filtered (UKF) angles vs encoders
//   * then Home() (uses the new MoveAndWait helper) and Stop()
// KEEP CLEAR OF THE ARM: it moves for about 40 s during Start().
#include <iostream>
#include <iomanip>
#include <atomic>
#include <thread>
#include <cmath>
#include "RobotInterface.hpp"

static double StepDeg(const std::array<double,4>& a, const std::array<double,4>& b) {
    double na = std::sqrt(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]+a[3]*a[3]), nb = std::sqrt(b[0]*b[0]+b[1]*b[1]+b[2]*b[2]+b[3]*b[3]);
    if (na < 0.5 || nb < 0.5) return 0.0;
    double d = std::fabs(a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3]) / (na*nb);
    return 2.0 * std::acos(std::min(1.0, d)) * 180.0 / M_PI;
}

int main() {
    RobotInterface robot;
    std::atomic<bool> watch{true};
    auto t0 = std::chrono::steady_clock::now();
    auto secs = [&]{ return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };

    std::thread watcher([&]{
        RobotState prev = robot.GetState();
        while (watch) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            RobotState s = robot.GetState();
            double a = StepDeg(prev.raw_imu_q2, s.raw_imu_q2), w = StepDeg(prev.raw_imu_q5, s.raw_imu_q5);
            if (a > 5) std::cout << "  [watch " << std::fixed << std::setprecision(2) << secs() << " s] ARM IMU step " << a << " deg" << std::endl;
            if (w > 5) std::cout << "  [watch " << std::fixed << std::setprecision(2) << secs() << " s] WRIST IMU step " << w << " deg" << std::endl;
            prev = s;
        }
    });

    int rc = robot.Start();
    double t_start = secs();
    std::cout << "\nStart() returned " << rc << " after " << std::fixed << std::setprecision(1) << t_start << " s" << std::endl;
    if (rc != 0) { watch = false; watcher.join(); return 1; }

    std::cout << "\n10 s with the arm still: UKF angle - encoder angle [deg]" << std::endl;
    double worst = 0;
    for (int k = 0; k < 10; ++k) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        RobotState s = robot.GetState();
        std::cout << std::setw(5) << std::setprecision(1) << secs() << " s  enc";
        for (double v : s.raw_encoders) std::cout << std::setw(7) << std::setprecision(1) << v;
        std::cout << "  | diff";
        for (int j = 0; j < 6; ++j) { double d = s.ukf_angles[j] - s.raw_encoders[j]; worst = std::max(worst, std::fabs(d)); std::cout << std::setw(7) << std::setprecision(2) << d; }
        std::cout << std::endl;
    }
    std::cout << "Largest |UKF - encoder| while still: " << std::setprecision(2) << worst << " deg" << std::endl;

    std::cout << "\nCalling Home()..." << std::endl;
    robot.Home();
    watch = false; watcher.join();
    robot.Stop();
    std::cout << "Done after " << std::setprecision(1) << secs() << " s" << std::endl;
    return 0;
}
