/*
 * 261214_wheel_id.cpp : drives ONE motor at a time with a short slow pulse and reports which encoder pair counted,
 * to map motors, wheels and encoder pins. Stop serial_teleop first (only one pigpio program at a time).
 *
 * Runs until told to quit. Commands arrive as a file the Jetson writes over SSH:
 *   echo 0 > /tmp/wheel_cmd    pulse motor 0 (0 BACK RIGHT, 1 BACK LEFT, 2 FRONT RIGHT, 3 FRONT LEFT: labels from teleop)
 *   echo "0 18" > /tmp/wheel_cmd   same at 18 % PWM peak (default 12, at most 25)
 *   echo q > /tmp/wheel_cmd    quit
 * Each result is printed and appended to /tmp/wheel_result.
 *
 * Pulse: "forward" for that motor's side, PWM ramps 0 -> peak in 0.2 s, holds 0.3 s, ramps down 0.2 s.
 * 2026-12-14: 12 % made motor 0 hum without turning its wheel (on the floor): breakaway is above 12 %.
 * SAFETY: PWM to 0 at once if any encoder pair passes 0.3 wheel turn (960 counts), on Ctrl-C, and on exit.
 *
 * Results 2026-12-14 (cart in the air; 12 % spins a free wheel ~1/3 turn in 0.4 s):
 *   motor 0 BACK RIGHT  (PWM 19, DIR 26) -> encoder pair (5,6), back right wheel, counts negative on forward
 *   motor 1 BACK LEFT   (PWM 13, DIR 22) -> encoder pair (17,27), back left wheel, counts positive on forward
 *     (8 % in the air: +369 counts = 0.12 turn; pair (23,24) also showed 2/2 edges, its first ever)
 *   motor 2 FRONT RIGHT (PWM 12, DIR 16) -> front right wheel turned visibly, but pair (20,21) counted only +4 and +8
 *     (2/2 and 4/4 edges): that encoder is wired to (20,21) but loses almost all its pulses. Check its wires / Vcc.
 *   motor 3 FRONT LEFT  (PWM 18, DIR 25) -> front left wheel. Hummed without turning at 8 % and 12 % (in the air, where
 *     the back right turns at 12 %); turned at 18 %. Pair (23,24) gave 0 edges: that encoder is dead or unplugged.
 * Summary: every motor label in serial_teleop matches its wheel. Encoders: back right (5,6) and back left (17,27) work;
 *   front right (20,21) loses pulses; front left (23,24) gives nothing.
 *
 * Build: make   (src/261214_wheel_id.cpp -> build/261214_wheel_id)
 * Run:   sudo ./build/261214_wheel_id
 */
#include <pigpio.h>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>

// motors (BCM), same as serial_teleop.cpp
struct MotorPins { const char* name; unsigned pwm, dir; char side; };
static const MotorPins MOTORS[4] = {{"BACK RIGHT", 19, 26, 'R'}, {"BACK LEFT", 13, 22, 'L'},
                                    {"FRONT RIGHT", 12, 16, 'R'}, {"FRONT LEFT", 18, 25, 'L'}};
static constexpr unsigned PWM_FREQUENCY = 1000, PWM_RANGE = 1000;
static constexpr unsigned ENC[8] = {5, 6, 17, 27, 20, 21, 23, 24};  // pairs (A,B): (5,6) (17,27) (20,21) (23,24)
static constexpr double MAX_COUNTS = 960.0;

static volatile int32_t g_quad[4] = {};
static volatile uint32_t g_edges[8] = {};
static volatile uint8_t g_level[8] = {};
static volatile std::sig_atomic_t g_stop = 0;

static void on_edge(int, int level, uint32_t, void* user) {
    if (level > 1) return;
    const unsigned i = static_cast<unsigned>(reinterpret_cast<uintptr_t>(user)), p = i / 2;
    const uint8_t prev = static_cast<uint8_t>((g_level[2 * p] << 1) | g_level[2 * p + 1]);
    g_level[i] = static_cast<uint8_t>(level);
    const uint8_t cur = static_cast<uint8_t>((g_level[2 * p] << 1) | g_level[2 * p + 1]);
    static const int8_t step[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
    g_quad[p] = g_quad[p] + step[(prev << 2) | cur];
    g_edges[i] = g_edges[i] + 1;
}
static void all_off() {
    for (const auto& m : MOTORS) { gpioPWM(m.pwm, 0); gpioWrite(m.dir, 0); }
}
static void set_duty(const MotorPins& m, double pct) {
    gpioPWM(m.pwm, static_cast<unsigned>(std::lround(std::max(0.0, std::min(100.0, pct)) * PWM_RANGE / 100.0)));
}

static void pulse(int k, double PEAK) {
    const MotorPins& m = MOTORS[k];
    int32_t q0[4]; uint32_t e0[8];
    for (int p = 0; p < 4; ++p) q0[p] = g_quad[p];
    for (int i = 0; i < 8; ++i) e0[i] = g_edges[i];
    gpioWrite(m.dir, m.side == 'R' ? 1 : 0);  // "forward" as in serial_teleop: R -> dir high, L -> dir low
    const auto t0 = std::chrono::steady_clock::now();
    bool abort = false;
    while (!g_stop) {
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (t > 0.7) break;
        const double duty = t < 0.2 ? PEAK * t / 0.2 : t < 0.5 ? PEAK : PEAK * (0.7 - t) / 0.2;
        set_duty(m, duty);
        for (int p = 0; p < 4; ++p) if (std::abs(g_quad[p] - q0[p]) > MAX_COUNTS) abort = true;
        if (abort) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    all_off();
    std::this_thread::sleep_for(std::chrono::milliseconds(800));  // let it coast to a stop before reading
    char line[400];
    int n = std::snprintf(line, sizeof line, "motor %d %-11s (pwm GPIO%u dir GPIO%u side %c) peak %.0f%%%s |", k, m.name, m.pwm,
                          m.dir, m.side, PEAK, abort ? " SAFETY STOP" : "");
    for (int p = 0; p < 4; ++p)
        n += std::snprintf(line + n, sizeof line - n, " (%u,%u) %+5d", ENC[2 * p], ENC[2 * p + 1], g_quad[p] - q0[p]);
    n += std::snprintf(line + n, sizeof line - n, " | edges");
    for (int i = 0; i < 8; ++i) n += std::snprintf(line + n, sizeof line - n, " %u", g_edges[i] - e0[i]);
    std::printf("%s\n", line);
    std::fflush(stdout);
    std::ofstream("/tmp/wheel_result", std::ios::app) << line << "\n";
}

int main() {
    std::signal(SIGINT, [](int) { g_stop = 1; });
    std::signal(SIGTERM, [](int) { g_stop = 1; });
    gpioCfgSetInternals(gpioCfgGetInternals() | PI_CFG_NOSIGHANDLER);
    if (gpioInitialise() < 0) { std::printf("pigpio init failed (sudo? serial_teleop still running?)\n"); return 1; }
    for (const auto& m : MOTORS) {
        gpioSetMode(m.pwm, PI_OUTPUT); gpioSetMode(m.dir, PI_OUTPUT);
        gpioSetPWMfrequency(m.pwm, PWM_FREQUENCY); gpioSetPWMrange(m.pwm, PWM_RANGE);
    }
    all_off();
    for (unsigned i = 0; i < 8; ++i) {
        gpioSetMode(ENC[i], PI_INPUT); gpioSetPullUpDown(ENC[i], PI_PUD_UP);
        g_level[i] = static_cast<uint8_t>(gpioRead(ENC[i]));
        gpioSetAlertFuncEx(ENC[i], on_edge, reinterpret_cast<void*>(static_cast<uintptr_t>(i)));
    }
    std::remove("/tmp/wheel_cmd");
    std::printf("wheel_id ready. Waiting for /tmp/wheel_cmd (0-3 = pulse motor, q = quit). Ctrl-C stops.\n");
    std::fflush(stdout);
    while (!g_stop) {
        std::ifstream f("/tmp/wheel_cmd");
        std::string c;
        double pct = 12.0;
        if (f >> c) {
            if (!(f >> pct)) pct = 12.0;
            f.close();
            std::remove("/tmp/wheel_cmd");
            if (c == "q") break;
            const int k = std::atoi(c.c_str());
            if (c.size() == 1 && k >= 0 && k < 4) pulse(k, std::max(0.0, std::min(25.0, pct)));  // never above 25 %
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    all_off();
    for (unsigned pin : ENC) gpioSetAlertFuncEx(pin, nullptr, nullptr);
    gpioTerminate();
    std::printf("wheel_id stopped, all motors off.\n");
    return 0;
}
