// base_link_test.cpp : BaseInterface -> virtual serial port (openpty) -> a copy of serial_teleop.cpp's parser.
// Checks the packets decode with the Pi's own CRC/resync logic, the 50 Hz keep-alive rate, and brake on Stop().
#include <pty.h>
#include <vector>
#include <cstdio>
#include "BaseInterface.hpp"
// ---- copied from serial_teleop.cpp ----
static uint8_t compute_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) { crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1); }
    return crc;
}
struct Pkt { double t; uint8_t flags, speed; };
static void parse(std::vector<uint8_t>& rx, std::vector<Pkt>& out, double now, long& bad) {
    while (rx.size() >= 5) {
        if (rx[0] != 0xAA || rx[1] != 0xBB) { rx.erase(rx.begin()); continue; }
        if (compute_crc8(rx.data(), 4) != rx[4]) { rx.erase(rx.begin()); ++bad; continue; }
        out.push_back({now, rx[2], rx[3]});
        rx.erase(rx.begin(), rx.begin() + 5);
    }
}
int main() {
    int master, slave; char name[64];
    if (openpty(&master, &slave, name, nullptr, nullptr) != 0) { perror("openpty"); return 1; }
    base::BaseInterface b;
    if (!b.Start(name)) return 1;
    std::vector<uint8_t> rx; std::vector<Pkt> got; long bad = 0;
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    bool stopped = false;
    // fake Pi telemetry, same layout as proposal_firmware/pi_base/serial_teleop.cpp send_telemetry()
    auto put = [](uint8_t* q, uint32_t v) { for (int k = 0; k < 4; ++k) q[k] = uint8_t(v >> (8 * k)); };
    uint8_t seq = 0; double last_tx = 0; int32_t quad = 0;
    while (now() < 2.2) {
        if (now() - last_tx >= 0.02) {
            last_tx = now(); quad -= 37;
            uint8_t q[59] = {0xAA, 0xCC, seq++};
            put(q + 3, uint32_t(now() * 1000)); put(q + 7, uint32_t(quad)); put(q + 11, 1234);
            for (int k = 0; k < 8; ++k) put(q + 23 + 4 * k, 1000u * k + seq);
            q[55] = uint8_t(int8_t(-45)); q[56] = 45; q[57] = 0x02; q[58] = compute_crc8(q, 58);
            if (seq == 30) q[40] ^= 0xFF;                 // one corrupted packet
            if (seq != 50) { if (write(master, q, 59) < 0) return 1; }   // one dropped packet
            if (seq == 60) { const uint8_t junk[3] = {0xAA, 0x00, 0xAA}; if (write(master, junk, 3) < 0) return 1; }  // garbage between packets
        }
        const double t = now();
        if (t > 0.5 && t < 1.0) b.Set(base::FORWARD | base::LEFT, 45);
        else if (t >= 1.0 && t < 1.5) b.Reverse(130);  // clamped to 100
        else if (t >= 1.5 && !stopped) {
            const auto o = b.Odometry();
            printf("telemetry: valid %d packets %ld lost %ld crc_errors %ld | quad0 %d (expect %d) quad1 %d | edges[7] %u | pwm %d/%d status 0x%02x\n",
                   o.valid, o.packets, o.lost, o.crc_errors, o.quad[0], quad, o.quad[1], o.edges[7], o.pwm_left, o.pwm_right, o.status);
            b.Stop(); stopped = true; }
        uint8_t buf[256]; fd_set f; FD_ZERO(&f); FD_SET(master, &f); timeval tv{0, 5000};
        if (select(master + 1, &f, nullptr, nullptr, &tv) > 0) { ssize_t n = read(master, buf, sizeof buf); if (n > 0) rx.insert(rx.end(), buf, buf + n); }
        parse(rx, got, now(), bad);
    }
    auto count = [&](double a, double z, uint8_t fl, uint8_t sp) { int n = 0; for (auto& p : got) n += p.t > a && p.t < z && p.flags == fl && p.speed == sp; return n; };
    printf("packets decoded %zu, CRC failures %ld, sent %ld\n", got.size(), bad, b.PacketsSent());
    printf("0.1-0.5 s brake        : %d packets (expect ~20)\n", count(0.1, 0.5, 0x10, 0));
    printf("0.55-0.95 s fwd+left 45: %d packets (expect ~20)\n", count(0.55, 0.95, 0x05, 45));
    printf("1.05-1.45 s reverse 100: %d packets (expect ~20)\n", count(1.05, 1.45, 0x02, 100));
    printf("last packet: flags 0x%02x speed %d (expect brake 0x10, 0)\n", got.back().flags, got.back().speed);
    double gap = 0; for (size_t i = 1; i < got.size(); ++i) if (got[i].t < 1.5) gap = std::max(gap, got[i].t - got[i - 1].t);
    printf("largest gap between packets %.1f ms (Pi watchdog: 500 ms)\n", gap * 1000);
    uint8_t p[5]; base::MakePacket(base::FORWARD | base::LEFT, 45, p);
    printf("example packet FORWARD|LEFT 45: %02X %02X %02X %02X %02X\n", p[0], p[1], p[2], p[3], p[4]);
    return 0;
}
