
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>

#include "MyCobotDirect.hpp"
#include "ImuSensor.hpp"
#include "port_discovery.hpp"

using namespace std::chrono_literals;

volatile std::sig_atomic_t interrupted = 0;

void signal_handler(int) {
    interrupted = 1;
}

int main() {
    constexpr int SPEED = 10;
    constexpr double ANGLE = 30.0;
    constexpr double TOL = 1.5;

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    const char* names[] = {
        "ARM", "WRIST", "BASE", "FOREARM"
    };

    static_assert(sensor::NUM_IMUS == 4);

    // Discover devices
    RobotPorts ports = autoDiscoverDevices();

    if (ports.arm_port.empty() ||
        ports.imu_port.empty()) {
        std::cerr << "Device discovery failed.\n";
        return 1;
    }

    // Start IMU reader
    sensor::ImuMultiplexer imu(
        ports.imu_port, B500000
    );

    imu.Start();

    // Wait for actual incoming IMU packets
    auto deadline =
        std::chrono::steady_clock::now() + 15s;

    bool ready = false;
    uint32_t previous = imu.imu_array[0].GetTimestamp();

    while (!interrupted &&
           std::chrono::steady_clock::now() < deadline) {
        uint32_t ts = imu.imu_array[0].GetTimestamp();

        if (ts != 0 && ts != previous) {
            ready = true;

            for (int i = 0; i < sensor::NUM_IMUS; ++i) {
                auto q = imu.imu_array[i].GetRawQuaternion();

                double norm2 = 0;
                for (double v : q) norm2 += v * v;

                if (imu.imu_array[i].GetTimestamp() == 0 ||
                    !std::isfinite(norm2) ||
                    norm2 < 0.5 || norm2 > 1.5) {
                    ready = false;
                }
            }

            if (ready) break;
        }

        previous = ts;
        std::this_thread::sleep_for(20ms);
    }

    if (!ready || interrupted) {
        std::cerr << "Four IMUs not ready. Abort.\n";
        imu.Stop();
        return 1;
    }

    // Connect robot
    mycobot::MyCobotDirect robot;

    if (!robot.Connect(ports.arm_port, B1000000)) {
        std::cerr << "Robot connection failed.\n";
        imu.Stop();
        return 1;
    }

    const mycobot::Angles home = {0, 0, 0, 0, 0, 0};

    auto at_target = [&](const mycobot::Angles& target) {
        mycobot::Angles actual{};

        if (!robot.GetAngles(actual))
            return false;

        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(actual[i]) ||
                std::abs(actual[i] - target[i]) > TOL)
                return false;
        }

        return true;
    };

    // Require a safe initial home position
    if (!at_target(home) || interrupted) {
        std::cerr << "Robot must be at home. Abort.\n";
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    // Operator confirmation
    std::cerr << "Clear the workspace. "
              << "Type YES to start motion: ";

    std::string answer;
    std::cin >> answer;

    if (answer != "YES" || interrupted) {
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    std::atomic<bool> running{true};
    std::atomic<bool> imu_fault{false};
    std::atomic<int> joint{0};
    std::atomic<int> phase{0};

    // CSV header
    std::cout << "time_s,joint,phase";

    for (auto name : names) {
        std::cout << "," << name << "_w"
                  << "," << name << "_x"
                  << "," << name << "_y"
                  << "," << name << "_z"
                  << "," << name << "_ts"
                  << "," << name << "_calib";
    }

    std::cout << "\n";

    auto start = std::chrono::steady_clock::now();

    // Continuous quaternion logging
    std::thread logger([&]() {
        auto next = std::chrono::steady_clock::now();

        uint32_t last_ts = imu.imu_array[0].GetTimestamp();
        auto last_fresh = next;

        while (running) {
            auto now = std::chrono::steady_clock::now();

            double t = std::chrono::duration<double>(
                now - start
            ).count();

            uint32_t ts = imu.imu_array[0].GetTimestamp();

            if (ts != last_ts) {
                last_ts = ts;
                last_fresh = now;
            }

            if (now - last_fresh > 500ms)
                imu_fault = true;

            std::cout << std::fixed
                      << std::setprecision(6)
                      << t << "," << joint.load()
                      << "," << phase.load();

            for (int i = 0; i < sensor::NUM_IMUS; ++i) {
                auto& s = imu.imu_array[i];
                auto q = s.GetRawQuaternion();

                double norm2 = 0;

                for (double v : q) {
                    std::cout << "," << v;
                    norm2 += v * v;
                }

                std::cout << "," << s.GetTimestamp()
                          << "," << int(s.GetCalibration());

                if (!std::isfinite(norm2) ||
                    norm2 < 0.5 || norm2 > 1.5) {
                    imu_fault = true;
                }
            }

            std::cout << std::endl;

            next += 20ms;
            std::this_thread::sleep_until(next);
        }
    });

    auto healthy = [&]() {
        return !interrupted && !imu_fault.load();
    };

    auto hold = [&](int milliseconds) {
        for (int t = 0; t < milliseconds; t += 20) {
            if (!healthy()) return false;
            std::this_thread::sleep_for(20ms);
        }
        return healthy();
    };

    robot.PowerOn();

    // Move with encoder verification
    auto move = [&](const mycobot::Angles& target) {
        if (!healthy()) return false;

        robot.WriteAngles(target, SPEED);

        auto limit =
            std::chrono::steady_clock::now() + 15s;

        int consecutive = 0;

        while (healthy() &&
               std::chrono::steady_clock::now() < limit) {
            if (at_target(target)) {
                if (++consecutive >= 3)
                    return true;
            } else {
                consecutive = 0;
            }

            std::this_thread::sleep_for(50ms);
        }

        return false;
    };

    // Record initial stationary quaternion
    bool success = healthy() &&
                   at_target(home) &&
                   hold(2000);

    // Test J1 to J6
    for (int j = 0; j < 6 && success; ++j) {
        joint = j + 1;

        std::cerr << "Testing J" << j + 1 << "\n";

        mycobot::Angles target = home;
        target[j] = ANGLE;

        phase = 1;  // Moving to +30 deg
        if (!move(target)) {
            success = false;
            break;
        }

        phase = 2;  // Holding at +30 deg
        if (!hold(2000)) {
            success = false;
            break;
        }

        phase = 3;  // Returning home
        if (!move(home)) {
            success = false;
            break;
        }

        phase = 4;  // Holding at home
        success = hold(2000);
    }

    robot.StopRobot();

    running = false;
    logger.join();

    robot.Disconnect();
    imu.Stop();

    std::cerr << (success ?
        "Test completed.\n" :
        "Test aborted. Check robot position.\n");

    return success ? 0 : 1;
}
