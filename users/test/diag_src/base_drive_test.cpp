// base_drive_test.cpp : first Jetson -> Pi drive test over the USB link (Pi: 261214_serial_teleop /dev/ttyACM0).
// Slow, short pulses with the encoders watched the whole time:
//   1. listen 2 s (telemetry must be arriving, wheels still)
//   2. FORWARD at SPEED % for PULSE s, then brake 1.5 s
//   3. REVERSE at SPEED % for PULSE s, then brake 1.5 s
// SAFETY: brakes and ends immediately if any wheel passes MAX_TURNS from the start, if telemetry stops for 0.3 s,
// or on Ctrl-C. The Pi itself brakes if commands stop for 0.5 s (its watchdog) and ramps PWM at 60 %/s.
// Usage: base_drive_test [port=/dev/ttyGS0] [speed%=12] [pulse_s=0.6] [max_turns=0.5]
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include "BaseInterface.hpp"

static volatile std::sig_atomic_t g_stop = 0;

int main(int argc, char** argv) {
    const std::string port = argc > 1 ? argv[1] : "/dev/ttyGS0";
    const int speed = argc > 2 ? std::atoi(argv[2]) : 12;
    const double pulse = argc > 3 ? std::atof(argv[3]) : 0.6, max_turns = argc > 4 ? std::atof(argv[4]) : 0.5;
    if (speed > 25) { std::printf("speed %d%% refused: this test allows at most 25%%\n", speed); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });

    base::BaseInterface b;
    if (!b.Start(port)) return 1;  // starts by sending brake at 50 Hz
    std::ofstream log("/home/jetson/NLC_Lab_Arm/users/test/logs/base_drive_test.csv");
    log << "t,phase,flags,speed,q0,q1,q2,q3,pwm_l,pwm_r,status,packets,lost,crc\n";
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };

    // wait for telemetry
    while (!g_stop && now() < 3.0 && !b.Odometry().valid) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!b.Odometry().valid) { std::printf("no telemetry from the Pi on %s: is 261214_serial_teleop running?\n", port.c_str()); b.Stop(); return 1; }
    const base::Telemetry start = b.Odometry();
    std::printf("telemetry OK. start counts %d %d %d %d\n", start.quad[0], start.quad[1], start.quad[2], start.quad[3]);

    struct Phase { const char* name; uint8_t flags; int speed; double dur; };
    const Phase phases[] = {{"listen", base::BRAKE, 0, 2.0},
                            {"forward", base::FORWARD, speed, pulse}, {"brake", base::BRAKE, 0, 1.5},
                            {"reverse", base::REVERSE, speed, pulse}, {"brake", base::BRAKE, 0, 1.5}};
    std::string why = "done";
    for (const auto& ph : phases) {
        if (g_stop) { why = "Ctrl-C"; break; }
        std::printf("%-8s flags 0x%02x speed %d%% for %.1f s\n", ph.name, ph.flags, ph.speed, ph.dur);
        b.Set(ph.flags, ph.speed);
        const double te = now() + ph.dur;
        bool abort = false;
        while (now() < te && !g_stop) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const auto o = b.Odometry();
            const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - o.received).count();
            log << now() << "," << ph.name << "," << int(ph.flags) << "," << ph.speed;
            for (int k = 0; k < 4; ++k) log << "," << o.quad[k] - start.quad[k];
            log << "," << int(o.pwm_left) << "," << int(o.pwm_right) << "," << int(o.status) << "," << o.packets << "," << o.lost << "," << o.crc_errors << "\n";
            for (int k = 0; k < 4; ++k)
                if (std::abs(o.quad[k] - start.quad[k]) > max_turns * base::kCountsPerWheelTurn) { why = "SAFETY: wheel past limit"; abort = true; }
            if (age > 0.3) { why = "SAFETY: telemetry stopped"; abort = true; }
            if (abort) break;
        }
        if (abort || g_stop) break;
    }
    b.Brake();
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    const auto e = b.Odometry();
    std::printf("%s. wheel turns since start:", why.c_str());
    for (int k = 0; k < 4; ++k) std::printf(" %+.3f", (e.quad[k] - start.quad[k]) / base::kCountsPerWheelTurn);
    std::printf(" | packets %ld lost %ld crc %ld | log: logs/base_drive_test.csv\n", e.packets, e.lost, e.crc_errors);
    b.Stop();
    return 0;
}
