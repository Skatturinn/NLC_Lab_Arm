// BaseInterface.hpp : Jetson side of the serial link to the cart's Raspberry Pi 4 (serial_teleop.cpp).
// Sends the existing 5-byte packet, unchanged protocol:
//   [0] 0xAA  [1] 0xBB  [2] flags (0x01 fwd, 0x02 rev, 0x04 left, 0x08 right, 0x10 brake)  [3] speed 0-100 (PWM %)
//   [4] CRC-8 (poly 0x31, init 0x00) over bytes 0..3
// A thread re-sends the latest command at 50 Hz: the Pi brakes if no valid packet arrives for 0.5 s, so the
// command has to keep coming even when it does not change. Stop() / the destructor send brake first.
// With the Pi patch (proposal_firmware/pi_base) the Pi sends telemetry back every 20 ms (59 bytes):
//   AA CC seq u8 | Pi ms u32 | quadrature count of 4 encoder pin pairs i32 x4 | raw edges of 8 pins u32 x4 |
//   left PWM i8 | right PWM i8 | status (bit0 watchdog timed out, bit1 braking) | CRC-8 over the rest
// Without the patch the Pi sends nothing: everything still works, Odometry().valid just stays false.
// Port: the adapter's /dev/serial/by-id/ name (never the arm's CH340 or the ESP32's CP2102).
#pragma once
#include <atomic>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <string>
#include <termios.h>
#include <thread>
#include <sys/select.h>
#include <unistd.h>
#include <vector>
#include <algorithm>

namespace base {

enum Flags : uint8_t { FORWARD = 0x01, REVERSE = 0x02, LEFT = 0x04, RIGHT = 0x08, BRAKE = 0x10 };

// Same CRC as the Pi (Maxim/Dallas: poly 0x31, init 0x00, MSB first).
inline uint8_t Crc8(const uint8_t* d, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= d[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? uint8_t((crc << 1) ^ 0x31) : uint8_t(crc << 1);
    }
    return crc;
}
inline void MakePacket(uint8_t flags, uint8_t speed, uint8_t out[5]) {
    out[0] = 0xAA; out[1] = 0xBB; out[2] = flags; out[3] = speed > 100 ? 100 : speed;
    out[4] = Crc8(out, 4);
}

struct Telemetry {
    bool valid = false;                 // at least one telemetry packet received
    uint8_t seq = 0;
    uint32_t pi_ms = 0;                 // Pi clock
    int32_t quad[4]{};                  // quadrature counts, pin pairs (5,6) (17,27) (20,21) (23,24)
    uint32_t edges[8]{};                // raw edges per pin 5, 6, 17, 27, 20, 21, 23, 24
    int8_t pwm_left = 0, pwm_right = 0; // PWM the Pi applied (after its ramp)
    uint8_t status = 0;                 // bit0 watchdog timed out, bit1 braking
    std::chrono::steady_clock::time_point received{};  // Jetson time it arrived
    long packets = 0, lost = 0, crc_errors = 0;
};
constexpr size_t kTelemetrySize = 59;
// Cart geometry and encoders (Pololu #4693: 37Dx70L 50:1 24 V with 64 CPR encoder, 200 RPM no-load, 3 A stall):
// 64 counts per motor turn x 50:1 = 3200 counts per wheel turn; wheel 6 in = 152.4 mm diameter.
constexpr double kCountsPerWheelTurn = 64.0 * 50.0;
constexpr double kWheelDiameter = 0.1524;                                       // [m]
constexpr double kMetersPerCount = M_PI * kWheelDiameter / kCountsPerWheelTurn; // 0.150 mm
constexpr double kTrack = 0.2921, kWheelbase = 0.1143;
constexpr int kBackRight = 0, kBackLeft = 1;   // Telemetry::quad index of the two working encoders (map below)
// cart forward distance [m] from the back wheels: back left counts + on forward, back right counts -
inline double ForwardMeters(const Telemetry& t) {
    return (t.quad[kBackLeft] - t.quad[kBackRight]) / 2.0 * kMetersPerCount;
}
// Wheel map, measured 2026-12-14 with 261214_wheel_id (one motor pulsed at a time, cart in the air; Pi pins BCM).
// "forward" = the Pi's forward direction for that motor's side.
//   motor (teleop label)   PWM / DIR pins   encoder pair (A,B)   wheel (seen)   count on forward
//   BACK RIGHT             GPIO19 / 26      (5,6)   quad[0]      back right     negative
//   BACK LEFT              GPIO13 / 22      (17,27) quad[1]      back left      positive
//   FRONT RIGHT            GPIO12 / 16      (20,21) quad[2]      front right    FAULTY: wheel turned visibly but
//                                                                               only 4-8 counts (should be hundreds):
//                                                                               encoder loses pulses (wire / supply)
//   FRONT LEFT             GPIO18 / 25      (23,24) quad[3]      front left     DEAD: wheel turned at 18 % but
//                                                                               0 edges; also hums without turning
//                                                                               at 12 % in the air (stiffer motor?)
// Usable odometry today: back right (5,6) and back left (17,27) only. Left and right encoders count with
// opposite signs on "forward": forward speed = (quad[1] - quad[0]) / 2 * kMetersPerCount.                          // left-right, front-back [m]
inline uint32_t GetU32(const uint8_t* p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }

class BaseInterface {
public:
    // false: never write to the port, only read telemetry (monitoring / encoder tests: cannot drive the cart).
    // The Pi then gets no commands at all, so its motors stay at 0.
    std::atomic<bool> send_commands{true};
    ~BaseInterface() { Stop(); }

    // Opens the port (raw 8N1) and starts the 50 Hz sender. The first command is brake.
    bool Start(const std::string& port, int baud = 115200) {
        if (running_) return true;
        fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY);
        if (fd_ < 0) { std::cerr << "Base: cannot open " << port << ": " << std::strerror(errno) << std::endl; return false; }
        termios tty{};
        tcgetattr(fd_, &tty);
        cfmakeraw(&tty);
        const speed_t s = baud == 9600 ? B9600 : baud == 57600 ? B57600 : B115200;
        cfsetispeed(&tty, s); cfsetospeed(&tty, s);
        tty.c_cflag |= CLOCAL | CREAD;
        tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
        if (tcsetattr(fd_, TCSANOW, &tty) != 0) { ::close(fd_); fd_ = -1; return false; }
        tcflush(fd_, TCIFLUSH);  // drop telemetry the Pi wrote while nobody was reading (old, out of sequence)
        Set(BRAKE, 0);
        running_ = true;
        thread_ = std::thread(&BaseInterface::Loop, this);
        return true;
    }
    // Brakes (a few packets so the Pi certainly gets one), then stops the thread and closes the port.
    void Stop() {
        if (!running_) return;
        Set(BRAKE, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        running_ = false;
        if (thread_.joinable()) thread_.join();
        ::close(fd_);
        fd_ = -1;
    }

    // Latest command, sent every 20 ms until changed. e.g. Set(FORWARD | LEFT, 45)
    void Set(uint8_t flags, int speed_pct) {
        std::lock_guard<std::mutex> l(m_);
        flags_ = flags;
        speed_ = uint8_t(speed_pct < 0 ? 0 : speed_pct > 100 ? 100 : speed_pct);
    }
    void Forward(int s) { Set(FORWARD, s); }
    void Reverse(int s) { Set(REVERSE, s); }
    void TurnLeft(int s) { Set(LEFT, s); }    // spins in place (TURN_INNER_SCALE = -1 on the Pi)
    void TurnRight(int s) { Set(RIGHT, s); }
    void Brake() { Set(BRAKE, 0); }
    void Coast() { Set(0, 0); }               // flags 0: the Pi ramps down at its coast rate

    // What was last sent (for logging / the base estimator's prediction)
    void LastSent(uint8_t& flags, uint8_t& speed) const { std::lock_guard<std::mutex> l(m_); flags = flags_; speed = speed_; }
    long PacketsSent() const { return sent_; }
    Telemetry Odometry() const { std::lock_guard<std::mutex> l(m_); return tel_; }
    long WriteErrors() const { return errors_; }

private:
    void Loop() {
        auto next = std::chrono::steady_clock::now();
        while (running_) {
            next += std::chrono::milliseconds(20);  // 50 Hz
            uint8_t p[5];
            { std::lock_guard<std::mutex> l(m_); MakePacket(flags_, speed_, p); }
            if (!send_commands) {}
            else if (::write(fd_, p, 5) == 5) ++sent_;
            else if (++errors_ == 1) std::cerr << "Base: serial write failed: " << std::strerror(errno) << std::endl;
            // read telemetry until the next send is due
            while (running_ && std::chrono::steady_clock::now() < next) {
                const auto left = std::chrono::duration_cast<std::chrono::microseconds>(next - std::chrono::steady_clock::now());
                fd_set f; FD_ZERO(&f); FD_SET(fd_, &f);
                timeval tv{0, static_cast<suseconds_t>(std::max<int64_t>(0, left.count()))};
                if (select(fd_ + 1, &f, nullptr, nullptr, &tv) <= 0) continue;
                uint8_t buf[256];
                const ssize_t n = ::read(fd_, buf, sizeof buf);
                if (n > 0) { rx_.insert(rx_.end(), buf, buf + n); Parse(); }
            }
        }
    }
    // Same framing as the Pi's command parser: find AA CC, check the CRC, else drop one byte and retry.
    void Parse() {
        while (rx_.size() >= kTelemetrySize) {
            if (rx_[0] != 0xAA || rx_[1] != 0xCC) { rx_.erase(rx_.begin()); continue; }
            if (Crc8(rx_.data(), kTelemetrySize - 1) != rx_[kTelemetrySize - 1]) {
                rx_.erase(rx_.begin());
                std::lock_guard<std::mutex> l(m_); ++tel_.crc_errors; continue;
            }
            const uint8_t* p = rx_.data();
            std::lock_guard<std::mutex> l(m_);
            // the first 25 packets (0.5 s) may be a backlog the Pi's USB driver queued before we opened the port:
            // sequence gaps there are old data, not loss
            if (tel_.valid && tel_.packets >= 25) tel_.lost += uint8_t(p[2] - tel_.seq - 1);
            tel_.valid = true;
            tel_.seq = p[2];
            tel_.pi_ms = GetU32(p + 3);
            for (int k = 0; k < 4; ++k) tel_.quad[k] = int32_t(GetU32(p + 7 + 4 * k));
            for (int k = 0; k < 8; ++k) tel_.edges[k] = GetU32(p + 23 + 4 * k);
            tel_.pwm_left = int8_t(p[55]); tel_.pwm_right = int8_t(p[56]); tel_.status = p[57];
            tel_.received = std::chrono::steady_clock::now();
            ++tel_.packets;
            rx_.erase(rx_.begin(), rx_.begin() + kTelemetrySize);
        }
    }
    int fd_ = -1;
    std::thread thread_;
    std::atomic<bool> running_{false};
    mutable std::mutex m_;
    uint8_t flags_ = BRAKE, speed_ = 0;
    Telemetry tel_;
    std::vector<uint8_t> rx_;  // filled by the sender thread only
    std::atomic<long> sent_{0}, errors_{0};
};

}  // namespace base
