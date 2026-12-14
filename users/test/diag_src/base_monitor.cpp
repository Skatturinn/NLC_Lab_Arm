// base_monitor.cpp : listen-only view of the cart Pi's telemetry (encoder counts, applied PWM, status).
// Never sends anything, so it cannot drive the cart. Turn a wheel and see which pair moves.
// Usage: base_monitor /dev/serial/by-id/<the Pi's USB-serial adapter>   [baud, default 115200]
#include <csignal>
#include <cstdio>
#include <string>
#include "BaseInterface.hpp"
static volatile std::sig_atomic_t g_stop = 0;
int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: base_monitor <port> [baud]\n"); return 1; }
    const std::string port = argv[1];
    if (port.find("1a86") != std::string::npos || port.find("CP2102") != std::string::npos) {
        std::printf("refusing %s: that is the arm (CH340) or the IMU ESP32 (CP2102)\n", port.c_str()); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    base::BaseInterface b;
    b.send_commands = false;
    if (!b.Start(port, argc > 2 ? std::atoi(argv[2]) : 115200)) return 1;
    std::printf("listening on %s (sends nothing). Turn one wheel at a time. Ctrl-C to stop.\n", port.c_str());
    const char* pairs[4] = {"(5,6)", "(17,27)", "(20,21)", "(23,24)"};
    while (!g_stop) {
        const auto t = b.Odometry();
        if (!t.valid) std::printf("\rno telemetry yet (Pi patched? wiring TX->RX? baud?)      ");
        else {
            std::printf("\r");
            for (int k = 0; k < 4; ++k)
                std::printf("%s %7d = %6.2f turns  ", pairs[k], t.quad[k], t.quad[k] / base::kCountsPerWheelTurn);
            std::printf("| edges %u/%u %u/%u %u/%u %u/%u | pwm %d/%d st 0x%02x | pk %ld lost %ld crc %ld  ",
                        t.edges[0], t.edges[1], t.edges[2], t.edges[3], t.edges[4], t.edges[5], t.edges[6], t.edges[7],
                        t.pwm_left, t.pwm_right, t.status, t.packets, t.lost, t.crc_errors);
        }
        std::fflush(stdout);
        usleep(200000);
    }
    std::printf("\n");
    b.Stop();
    return 0;
}
