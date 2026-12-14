/*
 * encoder_check.cpp : stand-alone check of the 4 wheel encoders on the Pi (does not drive the motors and
 * does not touch serial_teleop). Run it, turn ONE wheel by hand exactly 10 turns forward, and read the counts.
 *
 * Expected for Pololu #4693 (37Dx70L 50:1, 64 CPR): 10 wheel turns = 32000 counts on one pair, ~0 on the others.
 * "bad" counts transitions where both channels changed at once: it should stay 0. If it climbs, the encoder is
 * missing edges (its supply is 3.17 V, below Pololu's 3.5 V minimum: this is the test for that).
 *
 * Build: g++ -std=c++17 -O2 -Wall encoder_check.cpp -o encoder_check -lpigpio -lrt -lpthread
 * Run:   sudo ./encoder_check          (stop serial_teleop first: only one pigpio program at a time)
 */
#include <pigpio.h>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <unistd.h>

static constexpr unsigned PINS[8] = {5, 6, 17, 27, 20, 21, 23, 24};  // pairs (A,B): (5,6) (17,27) (20,21) (23,24)
static volatile int32_t g_quad[4] = {};
static volatile uint32_t g_bad[4] = {}, g_edges[8] = {};
static volatile uint8_t g_level[8] = {};
static volatile std::sig_atomic_t g_stop = 0;

static void on_edge(int, int level, uint32_t, void* user) {
    if (level > 1) return;
    const unsigned i = static_cast<unsigned>(reinterpret_cast<uintptr_t>(user)), p = i / 2;
    const uint8_t prev = static_cast<uint8_t>((g_level[2 * p] << 1) | g_level[2 * p + 1]);
    g_level[i] = static_cast<uint8_t>(level);
    const uint8_t cur = static_cast<uint8_t>((g_level[2 * p] << 1) | g_level[2 * p + 1]);
    static const int8_t step[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
    const int8_t d = step[(prev << 2) | cur];
    if (d == 0 && prev != cur) g_bad[p] = g_bad[p] + 1;
    g_quad[p] = g_quad[p] + d;
    g_edges[i] = g_edges[i] + 1;
}

int main() {
    std::signal(SIGINT, [](int) { g_stop = 1; });
    gpioCfgSetInternals(gpioCfgGetInternals() | PI_CFG_NOSIGHANDLER);
    if (gpioInitialise() < 0) { std::printf("pigpio init failed (sudo? serial_teleop still running?)\n"); return 1; }
    for (unsigned i = 0; i < 8; ++i) {
        gpioSetMode(PINS[i], PI_INPUT);
        gpioSetPullUpDown(PINS[i], PI_PUD_UP);
        g_level[i] = static_cast<uint8_t>(gpioRead(PINS[i]));
        gpioSetAlertFuncEx(PINS[i], on_edge, reinterpret_cast<void*>(static_cast<uintptr_t>(i)));
    }
    std::printf("Turn one wheel by hand exactly 10 turns. Expect 32000 on one pair. Ctrl-C to stop.\n");
    std::printf("pair (pins)   count   wheel turns   bad   | edges A / B\n");
    while (!g_stop) {
        std::printf("\r");
        for (int p = 0; p < 4; ++p)
            std::printf("(%u,%u) %7d %6.2f %3u %5u/%-5u  ", PINS[2 * p], PINS[2 * p + 1], g_quad[p], g_quad[p] / 3200.0,
                        g_bad[p], g_edges[2 * p], g_edges[2 * p + 1]);
        std::fflush(stdout);
        usleep(100000);
    }
    std::printf("\n");
    for (unsigned pin : PINS) gpioSetAlertFuncEx(pin, nullptr, nullptr);
    gpioTerminate();
    return 0;
}
