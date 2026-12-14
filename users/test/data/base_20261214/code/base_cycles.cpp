// base_cycles.cpp : drives the cart forward one wheel turn (479 mm) and back, N times, logging the wheel encoders
// and the BASE IMU (ESP32 slot 2) at 100 Hz for the base estimator (logs/base_cycles.csv).
// Position from the two working encoders (map in BaseInterface.hpp): back left (17,27) counts + on forward,
// back right (5,6) counts - on forward; distance in wheel turns = (q1 - q0) / 2 / 3200.
// Each leg: command FORWARD/REVERSE at SPEED %, brake when within the coast distance of the target (learned from
// the previous legs), then 1.5 s still (the estimator uses these stops: velocity is known to be 0).
// SAFETY: brake and end if |position| > 1.6 turns, a leg takes > 8 s, telemetry stops for 0.3 s, or Ctrl-C.
// Usage: base_cycles [cycles=6] [speed%=12] [port=/dev/ttyGS0]
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <thread>
#include "BaseInterface.hpp"
#include "ImuSensor.hpp"

static volatile std::sig_atomic_t g_stop = 0;

int main(int argc, char** argv) {
    const int cycles = argc > 1 ? std::atoi(argv[1]) : 6;
    const int speed = argc > 2 ? std::atoi(argv[2]) : 12;
    const std::string port = argc > 3 ? argv[3] : "/dev/ttyGS0";
    if (speed > 20) { std::printf("speed %d%% refused (max 20%% here)\n", speed); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });

    sensor::ImuMultiplexer mux("/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0", B500000);
    mux.Start();
    base::BaseInterface b;
    if (!b.Start(port)) { mux.Stop(); return 1; }
    for (int i = 0; i < 100 && !b.Odometry().valid; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));  // IMU stream settles
    if (!b.Odometry().valid) { std::printf("no telemetry from the Pi\n"); b.Stop(); mux.Stop(); return 1; }
    if (mux.imu_array[2].GetTimestamp() == 0) { std::printf("no IMU data\n"); b.Stop(); mux.Stop(); return 1; }

    std::ofstream log("/home/jetson/NLC_Lab_Arm/users/test/logs/base_cycles.csv");
    log << "t,leg,target,flags,speed,q0,q1,q2,q3,pwm_l,pwm_r,status,tel_packets,pi_ms,esp_ms,qw,qx,qy,qz,gx,gy,gz,ax,ay,az\n";
    log << std::fixed << std::setprecision(5);
    const base::Telemetry s0 = b.Odometry();
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    auto pos = [&](const base::Telemetry& t) {  // wheel turns since start, back wheels
        return ((t.quad[1] - s0.quad[1]) - (t.quad[0] - s0.quad[0])) / 2.0 / base::kCountsPerWheelTurn;
    };
    int leg = 0; double target = 0; uint8_t flags = base::BRAKE; int spd = 0;
    std::string why = "done";
    auto sample = [&]() -> bool {  // log one row; false = safety stop
        const auto o = b.Odometry();
        auto& m = mux.imu_array[2];
        const auto q = m.GetNormalizedQuaternion();
        const auto g = m.GetGyro();
        log << now() << "," << leg << "," << target << "," << int(flags) << "," << spd;
        for (int k = 0; k < 4; ++k) log << "," << o.quad[k] - s0.quad[k];
        log << "," << int(o.pwm_left) << "," << int(o.pwm_right) << "," << int(o.status) << "," << o.packets << "," << o.pi_ms
            << "," << m.GetTimestamp() << "," << q[0] << "," << q[1] << "," << q[2] << "," << q[3] << "," << g[0] << "," << g[1]
            << "," << g[2] << "," << m.GetAccelX() << "," << m.GetAccelY() << "," << m.GetAccelZ() << "\n";
        const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - o.received).count();
        if (std::abs(pos(o)) > 1.6) { why = "SAFETY: past 1.6 turns"; return false; }
        if (age > 0.3) { why = "SAFETY: telemetry stopped"; return false; }
        return !g_stop;
    };
    auto hold = [&](double s) -> bool {
        const double te = now() + s;
        while (now() < te) { if (!sample()) return false; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        return true;
    };
    bool ok = hold(2.0);  // still at the start
    double coast = 0.12;  // turns travelled after the brake command, learned
    for (int c = 0; ok && c < cycles; ++c) {
        for (int dir : {+1, -1}) {
            ++leg;
            target = dir > 0 ? 1.0 : 0.0;
            const double start_leg = now();
            flags = dir > 0 ? base::FORWARD : base::REVERSE; spd = speed;
            b.Set(flags, spd);
            while (ok) {
                const double p = pos(b.Odometry());
                if (dir * (target - p) <= coast) break;
                if (now() - start_leg > 8.0) { why = "SAFETY: leg took > 8 s"; ok = false; break; }
                ok = sample();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            const double p_brake = pos(b.Odometry());
            flags = base::BRAKE; spd = 0;
            b.Brake();
            ok = ok && hold(1.5);
            if (!ok) break;
            const double p_end = pos(b.Odometry());
            coast = 0.5 * coast + 0.5 * std::max(0.0, dir * (p_end - p_brake));  // learn the coast distance
            std::printf("leg %2d %-7s braked at %+.3f, stopped at %+.3f turns (target %+.1f, coast %.3f)\n", leg,
                        dir > 0 ? "forward" : "back", p_brake, p_end, target, dir * (p_end - p_brake));
            std::fflush(stdout);
        }
    }
    flags = base::BRAKE; spd = 0;
    b.Brake();
    hold(1.0);
    std::printf("%s. final position %+.3f turns (%.0f mm) | log: logs/base_cycles.csv\n", why.c_str(), pos(b.Odometry()),
                pos(b.Odometry()) * base::kWheelDiameter * M_PI * 1000);
    b.Stop();
    mux.Stop();
    return 0;
}
