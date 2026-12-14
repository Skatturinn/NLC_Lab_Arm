// imu_monitor.cpp - live view of the ESP32 IMU stream, read through the lab's
// shared/arm/ImuSensor.hpp (the same parser RobotInterface uses).
//
// Opens ONLY the IMU board's serial port; never touches the arm.
//
//   make monitor                 (from ESP32/: picks the ESP32 port by USB id)
//   make monitor ARGS=10         (run 10 s and print plain lines, no screen refresh)
//   ./build/host/imu_monitor /dev/ttyUSB1 [seconds]
//
// Status per IMU:
//   OK       data arriving
//   MISSING  the firmware sends all zeros for it (not found / not answering)
//   STALE    no new packet for >200 ms (board rebooting, cable unplugged, ...)

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "ImuSensor.hpp"

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop = true; }

struct Euler { double roll, pitch, yaw; };

static Euler to_euler(const std::array<double, 4>& q) {  // degrees, ZYX
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    double s = std::fmax(-1.0, std::fmin(1.0, 2.0 * (w * y - z * x)));
    return {std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)) * 180.0 / M_PI,
            std::asin(s) * 180.0 / M_PI,
            std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) * 180.0 / M_PI};
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "Usage: %s <esp32-port> [seconds]\n  (use `make monitor` to pick the port safely)\n", argv[0]);
        return 1;
    }
    const char* port = argv[1];
    const double run_seconds = argc > 2 ? std::atof(argv[2]) : 0.0;  // 0 = until Ctrl+C
    const bool live = run_seconds <= 0.0;
    std::signal(SIGINT, on_sigint);

    // Slot order sent by ESP32/src/imu_firmware.cpp (and expected by RobotInterface)
    constexpr int N = sensor::NUM_IMUS;
    const char* names[N] = {"ARM    ", "WRIST  ", "BASE   ", "FOREARM"};
    const char* roles[N] = {"RobotInterface q_imu2", "RobotInterface q_imu5", "not used by RobotInterface",
                            "not used by RobotInterface yet"};

    sensor::ImuMultiplexer mux(port, B500000);
    mux.Start();

    using clock = std::chrono::steady_clock;
    const auto t_start = clock::now();
    uint32_t last_ts[N] = {};
    clock::time_point last_change[N];
    for (auto& t : last_change) t = t_start;
    int count[N] = {};
    double rate[N] = {};
    auto rate_window = t_start;
    auto next_print = t_start + std::chrono::milliseconds(300);  // let the first packets arrive

    while (!g_stop) {
        const auto now = clock::now();
        if (!live && now - t_start > std::chrono::duration<double>(run_seconds)) break;

        for (int i = 0; i < N; ++i) {
            uint32_t ts = mux.imu_array[i].GetTimestamp();
            if (ts != last_ts[i]) { last_ts[i] = ts; last_change[i] = now; ++count[i]; }
        }
        if (now - rate_window >= std::chrono::seconds(1)) {
            double secs = std::chrono::duration<double>(now - rate_window).count();
            for (int i = 0; i < N; ++i) { rate[i] = count[i] / secs; count[i] = 0; }
            rate_window = now;
        }

        if (now >= next_print) {
            next_print = now + std::chrono::milliseconds(live ? 100 : 1000);
            if (live) std::printf("\033[2J\033[H");  // clear screen, cursor home
            std::printf("NLC Lab IMU monitor  port %s  ESP32 clock %u ms%s\n", port, last_ts[0],
                        live ? "   (Ctrl+C to quit)" : "");
            std::printf("slot IMU    status   rate     quaternion  w       x       y       z    "
                        "  roll   pitch    yaw [deg]   lin.acc x/y/z [m/s^2]\n");
            // Until a full 1 s window has passed, show the rate measured so far.
            double partial = std::chrono::duration<double>(now - rate_window).count();
            double shown_rate[N];
            for (int i = 0; i < N; ++i)
                shown_rate[i] = (rate[i] > 0.0 || partial <= 0.0) ? rate[i] : count[i] / partial;
            for (int i = 0; i < N; ++i) {
                const auto& imu = mux.imu_array[i];
                auto raw = imu.GetRawQuaternion();
                double norm = std::sqrt(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2] + raw[3] * raw[3]);
                bool never = last_ts[i] == 0;
                bool stale = never || now - last_change[i] > std::chrono::milliseconds(200);
                const char* status = stale ? "STALE  " : (norm < 1e-6 ? "MISSING" : "OK     ");
                if (norm < 1e-6 || never) {
                    std::printf("[%d]  %s  %s %5.1f Hz   %s\n", i, names[i], status, shown_rate[i],
                                never ? "(no packet yet)" : "(all zeros: IMU not found / not answering)");
                    continue;
                }
                Euler e = to_euler({raw[0] / norm, raw[1] / norm, raw[2] / norm, raw[3] / norm});
                std::printf("[%d]  %s  %s %5.1f Hz   %+7.4f %+7.4f %+7.4f %+7.4f  %+7.1f %+7.1f %+7.1f    "
                            "%+6.2f %+6.2f %+6.2f\n",
                            i, names[i], status, shown_rate[i], raw[0], raw[1], raw[2], raw[3], e.roll, e.pitch, e.yaw,
                            imu.GetAccelX(), imu.GetAccelY(), imu.GetAccelZ());
            }
            for (int i = 0; i < N; ++i) std::printf("     [%d] = %s\n", i, roles[i]);
            std::printf("\n");
            std::fflush(stdout);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    mux.Stop();
    return 0;
}
