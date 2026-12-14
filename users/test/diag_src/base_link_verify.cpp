// base_link_verify.cpp : checks both directions of the Jetson <-> Pi link with the cart standing still.
// Every command sent here has speed 0, so the PWM stays 0 the whole time.
//   A  listen only, 2 s : Pi -> Jetson. Telemetry arrives at ~50 Hz, sequence numbers continuous, CRC ok.
//   B  send BRAKE,  2 s : Jetson -> Pi. The Pi's status must show "braking" (bit1) and no watchdog timeout (bit0).
//   C  send COAST (flags 0, speed 0), 2 s : the Pi must report status 0x00, i.e. it decoded the packet contents.
//   D  stop sending, 1.5 s : the Pi's watchdog must trip (bit0) about 0.5 s later, so it really was receiving.
// Usage: base_link_verify [port=/dev/ttyGS0]
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include "BaseInterface.hpp"
int main(int argc, char** argv) {
    const std::string port = argc > 1 ? argv[1] : "/dev/ttyGS0";
    base::BaseInterface b;
    b.send_commands = false;
    if (!b.Start(port)) return 1;
    auto wait = [](double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); };
    bool ok = true;
    auto check = [&](bool c, const char* what) { std::printf("  [%s] %s\n", c ? "PASS" : "FAIL", what); ok &= c; };

    std::printf("A  listen only (Pi -> Jetson)\n");
    wait(0.5);
    const auto a0 = b.Odometry();
    wait(2.0);
    const auto a1 = b.Odometry();
    const double rate = (a1.packets - a0.packets) / 2.0;
    std::printf("  telemetry %.1f packets/s, lost %ld, CRC errors %ld, status 0x%02x, pwm %d/%d\n", rate, a1.lost - a0.lost,
                a1.crc_errors - a0.crc_errors, a1.status, a1.pwm_left, a1.pwm_right);
    std::printf("  counts %d %d %d %d | edges", a1.quad[0], a1.quad[1], a1.quad[2], a1.quad[3]);
    for (int k = 0; k < 8; ++k) std::printf(" %u", a1.edges[k]);
    std::printf("\n");
    check(a1.valid && rate > 40 && rate < 60, "telemetry arriving at ~50 Hz");
    check(a1.lost - a0.lost == 0 && a1.crc_errors - a0.crc_errors == 0, "no lost or corrupted packets");
    check(a1.pwm_left == 0 && a1.pwm_right == 0, "PWM 0 (cart still)");

    std::printf("B  send BRAKE at 50 Hz (Jetson -> Pi)\n");
    b.send_commands = true; b.Brake();
    wait(2.0);
    const auto bb = b.Odometry();
    std::printf("  sent %ld packets, Pi status 0x%02x\n", b.PacketsSent(), bb.status);
    check((bb.status & 0x01) == 0 && (bb.status & 0x02), "Pi sees the stream (no watchdog) and the brake bit");

    std::printf("C  send COAST: flags 0, speed 0\n");
    b.Coast();
    wait(2.0);
    const auto cc = b.Odometry();
    std::printf("  Pi status 0x%02x, pwm %d/%d\n", cc.status, cc.pwm_left, cc.pwm_right);
    check(cc.status == 0x00, "Pi decoded the new command (brake bit cleared)");

    std::printf("D  stop sending\n");
    b.send_commands = false;
    const auto td = std::chrono::steady_clock::now();
    double trip = -1;
    while (std::chrono::steady_clock::now() - td < std::chrono::milliseconds(1500)) {
        if (trip < 0 && (b.Odometry().status & 0x01)) trip = std::chrono::duration<double>(std::chrono::steady_clock::now() - td).count();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::printf("  watchdog tripped after %.2f s\n", trip);
    check(trip > 0.4 && trip < 0.8, "Pi watchdog trips ~0.5 s after the commands stop");
    const auto e = b.Odometry();
    check(e.pwm_left == 0 && e.pwm_right == 0 && e.quad[0] == a1.quad[0] && e.quad[1] == a1.quad[1] &&
          e.quad[2] == a1.quad[2] && e.quad[3] == a1.quad[3], "cart stayed still (PWM 0, counts unchanged)");
    b.Stop();
    std::printf("%s\n", ok ? "LINK OK in both directions" : "LINK CHECK FAILED");
    return ok ? 0 : 1;
}
