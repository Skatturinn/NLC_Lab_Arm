/*
 * serial_teleop.cpp
 *
 * Serial byte-packet teleoperation for the 4-wheel cart (2 x MDD10A, 4 x Pololu 37D).
 *
 * Packet Format (5 bytes):
 *   [0] 0xAA   Header 1
 *   [1] 0xBB   Header 2
 *   [2] Flags  Bit 0 (0x01): Forward
 *              Bit 1 (0x02): Reverse
 *              Bit 2 (0x04): Left
 *              Bit 3 (0x08): Right
 *              Bit 4 (0x10): Brake
 *   [3] Speed  0 - 100 (PWM duty %)
 *   [4] CRC-8  CRC-8 (poly 0x31, init 0x00) over bytes [0..3]
 *
 * ADDED 2026-12-14: wheel encoder counting + telemetry back to the Jetson (driving is unchanged).
 * Telemetry packet, Pi -> Jetson, every 20 ms (59 bytes, all integers little-endian):
 *   [0] 0xAA  [1] 0xCC  [2] seq (u8, +1 per packet)  [3..6] Pi time ms (u32)
 *   [7..22]  quadrature count of the 4 encoder pin pairs (i32 x4): (5,6) (17,27) (20,21) (23,24)
 *   [23..54] raw edge count of each of the 8 encoder pins (u32 x8), same order as ENCODER_PINS
 *   [55] left PWM applied (i8, -100..100, after the ramp)  [56] right PWM applied (i8)
 *   [57] status: bit0 watchdog timed out, bit1 braking   [58] CRC-8 over [0..57]
 * Counts are running totals (a lost packet loses no distance). Pololu 37D encoders are A/B quadrature,
 * 64 counts per MOTOR turn counting every edge of both channels; 37Dx70L 50:1 -> 3200 counts per wheel turn
 * (6 in wheel: 0.15 mm per count). Up to ~10.7k edges/s per motor at the no-load 200 RPM.
 * WIRING CHECK: encoder Vcc (blue) is 3.5-20 V and A/B swing 0..Vcc. With Vcc = 5 V the A/B lines must be
 * brought down to 3.3 V (divider or level shifter) before the Pi pins, and the pull-ups set to PI_PUD_OFF.
 * Raw edge counts are sent too, as a check (a pair with A edges but no B edges = a loose wire), and because
 * which wheel each pin pair belongs to is not confirmed yet (spin one wheel by hand and see which counter moves).
 * Build:
 *     g++ -std=c++17 -O2 -Wall serial_teleop.cpp -o serial_teleop -lpigpio -lrt -lpthread
 * Run:
 *     sudo ./serial_teleop /dev/ttyAMA0 115200
 */

#include <pigpio.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

// -----------------------------
// Settings
// -----------------------------
static constexpr unsigned PWM_FREQUENCY = 1000;  // Hz
static constexpr unsigned PWM_RANGE = 1000;      // 0.1% resolution
static constexpr double PWM_CEILING = 100.0;

// Ramp rates, in PWM % per second
static constexpr double ACCEL_RATE = 60.0;   // speeding up
static constexpr double COAST_RATE = 30.0;   // slowing down when idle (flags == 0)
static constexpr double BRAKE_RATE = 100.0;  // slowing down on brake bit or connection timeout

// Tank turning inner wheel multiplier (-1.0 = spin in place, 0.0 = pivot, 0.5 = wide arc)
static constexpr double TURN_INNER_SCALE = -1.0;

// Safety timeouts
static constexpr double COMMAND_TIMEOUT = 0.50;  // s (0.5s continuation before auto-braking)
static constexpr double LOOP_DT = 0.02;          // s (50 Hz control loop)

// Protocol constants
static constexpr uint8_t HEADER_1 = 0xAA;
static constexpr uint8_t HEADER_2 = 0xBB;
static constexpr size_t PACKET_SIZE = 5;

enum FlagBits : uint8_t {
    FLAG_FORWARD = 0x01,
    FLAG_REVERSE = 0x02,
    FLAG_LEFT    = 0x04,
    FLAG_RIGHT   = 0x08,
    FLAG_BRAKE   = 0x10
};

// -----------------------------
// Motor control pins (BCM)
// -----------------------------
static constexpr unsigned FR_PWM = 12, FR_DIR = 16;
static constexpr unsigned BR_PWM = 19, BR_DIR = 26;
static constexpr unsigned FL_PWM = 18, FL_DIR = 25;
static constexpr unsigned BL_PWM = 13, BL_DIR = 22;
static constexpr unsigned ENCODER_PINS[] = {5, 6, 17, 27, 20, 21, 23, 24};

// ADDED: encoder counting (pigpio alert callbacks, run in pigpio's thread; sampled every 5 us)
static constexpr size_t NUM_ENC_PINS = sizeof(ENCODER_PINS) / sizeof(ENCODER_PINS[0]);
static volatile uint32_t g_edges[NUM_ENC_PINS] = {};   // edges seen on each pin
static volatile int32_t g_quad[NUM_ENC_PINS / 2] = {};  // quadrature count of each pin pair
static volatile uint32_t g_quad_err[NUM_ENC_PINS / 2] = {};  // impossible transitions (both pins changed)
static volatile uint8_t g_level[NUM_ENC_PINS] = {};
static constexpr uint8_t TELEMETRY_HEADER_2 = 0xCC;
static constexpr size_t TELEMETRY_SIZE = 59;
static constexpr double TELEMETRY_DT = 0.02;  // s

static void on_encoder_edge(int gpio, int level, uint32_t /*tick*/, void* user) {
    if (level > 1) return;  // 2 = watchdog timeout, not an edge
    const size_t i = reinterpret_cast<uintptr_t>(user);
    const size_t pair = i / 2;
    const uint8_t prev = static_cast<uint8_t>((g_level[2 * pair] << 1) | g_level[2 * pair + 1]);
    g_level[i] = static_cast<uint8_t>(level);
    const uint8_t cur = static_cast<uint8_t>((g_level[2 * pair] << 1) | g_level[2 * pair + 1]);
    static const int8_t step[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
    const int8_t d = step[(prev << 2) | cur];
    if (d == 0 && prev != cur) g_quad_err[pair] = g_quad_err[pair] + 1;
    g_quad[pair] = g_quad[pair] + d;
    g_edges[i] = g_edges[i] + 1;
    (void)gpio;
}

static void put_u32(uint8_t* p, uint32_t v) { for (int k = 0; k < 4; ++k) p[k] = static_cast<uint8_t>(v >> (8 * k)); }

static void send_telemetry(int fd, uint8_t seq, double left_cmd, double right_cmd, bool timed_out, bool braking) {
    uint8_t p[TELEMETRY_SIZE];
    p[0] = HEADER_1; p[1] = TELEMETRY_HEADER_2; p[2] = seq;
    put_u32(p + 3, gpioTick() / 1000);  // ms since pigpio start (wraps after ~71 min of us ticks: use differences)
    for (size_t k = 0; k < NUM_ENC_PINS / 2; ++k) put_u32(p + 7 + 4 * k, static_cast<uint32_t>(g_quad[k]));
    for (size_t k = 0; k < NUM_ENC_PINS; ++k) put_u32(p + 23 + 4 * k, g_edges[k]);
    p[55] = static_cast<uint8_t>(static_cast<int8_t>(std::lround(left_cmd)));
    p[56] = static_cast<uint8_t>(static_cast<int8_t>(std::lround(right_cmd)));
    p[57] = static_cast<uint8_t>((timed_out ? 0x01 : 0) | (braking ? 0x02 : 0));
    p[58] = 0;  // filled below
    uint8_t crc = 0x00;  // same CRC-8 as compute_crc8 (defined below)
    for (size_t i = 0; i < TELEMETRY_SIZE - 1; ++i) {
        crc ^= p[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x31) : static_cast<uint8_t>(crc << 1);
    }
    p[TELEMETRY_SIZE - 1] = crc;
    if (write(fd, p, TELEMETRY_SIZE) < 0 && errno != EAGAIN) { /* the Jetson is not reading: drop it */ }
}

static const double NEVER = -std::numeric_limits<double>::infinity();
static volatile std::sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

// -----------------------------
// CRC-8 Checksum (Maxim/Dallas: Poly 0x31, Init 0x00)
// -----------------------------
static uint8_t compute_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x80) {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x31);
            } else {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

// -----------------------------
// Motor Class
// -----------------------------
class Motor {
public:
    Motor(std::string name, unsigned pwm_pin, unsigned dir_pin, char side)
        : name_(std::move(name)), pwm_pin_(pwm_pin), dir_pin_(dir_pin),
          side_(static_cast<char>(std::toupper(side))) {}

    char side() const { return side_; }

    void setup() {
        gpioSetMode(pwm_pin_, PI_OUTPUT);
        gpioSetMode(dir_pin_, PI_OUTPUT);
        gpioWrite(dir_pin_, 0);
        gpioWrite(pwm_pin_, 0);
        gpioSetPWMfrequency(pwm_pin_, PWM_FREQUENCY);
        gpioSetPWMrange(pwm_pin_, PWM_RANGE);
        gpioPWM(pwm_pin_, 0);
        started_ = true;
        std::printf("✓ %s initialized: PWM=GPIO%u, DIR=GPIO%u, side=%c\n",
                    name_.c_str(), pwm_pin_, dir_pin_, side_);
    }

    void set_dir_raw(bool high) { gpioWrite(dir_pin_, high ? 1 : 0); }

    void set_duty(double duty) {
        duty = std::max(0.0, std::min(100.0, duty));
        gpioPWM(pwm_pin_, static_cast<unsigned>(std::lround(duty * PWM_RANGE / 100.0)));
        duty_ = duty;
    }

    void set_signed(double value) {
        double duty = std::round(std::min(100.0, std::fabs(value)) * 10.0) / 10.0;
        if (duty > 0) {
            int forward = value > 0 ? 1 : 0;
            if (forward != forward_) {
                forward_ = forward;
                set_dir_raw(side_ == 'R' ? forward != 0 : forward == 0);
            }
        }
        if (duty != duty_) set_duty(duty);
    }

    void stop() {
        if (started_) set_duty(0);
        gpioWrite(dir_pin_, 0);
        gpioWrite(pwm_pin_, 0);
    }

    void cleanup() {
        if (started_) stop();
        started_ = false;
    }

private:
    std::string name_;
    unsigned pwm_pin_, dir_pin_;
    char side_;
    bool started_ = false;
    int forward_ = -1;
    double duty_ = 0.0;
};

// -----------------------------
// Helpers
// -----------------------------
static double now_seconds() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

static std::vector<Motor> setup_gpio() {
    std::printf("\nSetting up GPIO...\n");
    for (size_t i = 0; i < NUM_ENC_PINS; ++i) {
        const unsigned pin = ENCODER_PINS[i];
        gpioSetMode(pin, PI_INPUT);
        gpioSetPullUpDown(pin, PI_PUD_UP);
        g_level[i] = static_cast<uint8_t>(gpioRead(pin));                                       // ADDED
        gpioSetAlertFuncEx(pin, on_encoder_edge, reinterpret_cast<void*>(static_cast<uintptr_t>(i)));  // ADDED
    }
    std::vector<Motor> motors;
    motors.emplace_back("BACK RIGHT", BR_PWM, BR_DIR, 'R');
    motors.emplace_back("BACK LEFT", BL_PWM, BL_DIR, 'L');
    motors.emplace_back("FRONT RIGHT", FR_PWM, FR_DIR, 'R');
    motors.emplace_back("FRONT LEFT", FL_PWM, FL_DIR, 'L');
    for (auto& m : motors) m.setup();
    return motors;
}

static speed_t parse_baud(int baud) {
    switch (baud) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default: throw std::runtime_error("Unsupported baud rate (use 9600, 19200, 38400, 57600, or 115200)");
    }
}

static int open_serial(const char* port, int baud) {
    int fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        throw std::runtime_error(std::string("Failed to open serial port ") + port + ": " + std::strerror(errno));
    }

    termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        throw std::runtime_error("tcgetattr failed on serial port");
    }

    cfmakeraw(&tty);
    speed_t spd = parse_baud(baud);
    cfsetispeed(&tty, spd);
    cfsetospeed(&tty, spd);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        throw std::runtime_error("tcsetattr failed on serial port");
    }
    tcflush(fd, TCIFLUSH);
    return fd;
}

static double slew(double current, double target, double max_step) {
    double delta = target - current;
    if (delta > max_step) return current + max_step;
    if (delta < -max_step) return current - max_step;
    return target;
}

// -----------------------------
// Main Serial Control Loop
// -----------------------------
struct Command {
    uint8_t flags = 0;
    double speed = 0.0;
    double timestamp = NEVER;
    bool received_any = false;
};

static void drive_loop(int serial_fd, std::vector<Motor>& motors) {
    std::vector<uint8_t> rx_buf;
    Command latest_cmd;

    double left_cmd = 0.0;
    double right_cmd = 0.0;
    double prev = now_seconds();
    bool was_timed_out = false;
    double last_tx = prev;  // ADDED
    uint8_t tx_seq = 0;     // ADDED

    while (!g_stop) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(serial_fd, &rfds);
        const double until_tx = std::max(0.001, last_tx + TELEMETRY_DT - now_seconds());  // ADDED: wake for telemetry
        timeval tv{0, static_cast<suseconds_t>(std::min(LOOP_DT, until_tx) * 1e6)};

        int r = select(serial_fd + 1, &rfds, nullptr, nullptr, &tv);
        if (r < 0) {
            if (errno == EINTR) continue;
            throw std::runtime_error("select() failed");
        }
        double now = now_seconds();

        // ---- Read incoming bytes ----
        if (r > 0 && FD_ISSET(serial_fd, &rfds)) {
            uint8_t data[256];
            ssize_t n = read(serial_fd, data, sizeof(data));
            if (n == 0) {
                // Serial device disconnected (e.g. USB-UART unplugged)
                throw std::runtime_error("Serial port disconnected (EOF)");
            }
            if (n < 0 && errno != EINTR && errno != EAGAIN) {
                throw std::runtime_error(std::string("Serial read() error: ") + std::strerror(errno));
            }
            if (n > 0) {
                rx_buf.insert(rx_buf.end(), data, data + n);
            }

            // ---- Parse & CRC-verify 5-byte packets ----
            while (rx_buf.size() >= PACKET_SIZE) {
                if (rx_buf[0] != HEADER_1) {
                    rx_buf.erase(rx_buf.begin());
                    continue;
                }
                if (rx_buf[1] != HEADER_2) {
                    rx_buf.erase(rx_buf.begin());
                    continue;
                }

                uint8_t expected_crc = compute_crc8(rx_buf.data(), PACKET_SIZE - 1);
                uint8_t received_crc = rx_buf[PACKET_SIZE - 1];

                if (expected_crc != received_crc) {
                    // Corrupted packet or false 0xAA 0xBB in payload:
                    // shift by 1 byte so we don't miss a real header inside the window
                    rx_buf.erase(rx_buf.begin());
                    continue;
                }

                // Valid packet verified
                latest_cmd.flags = rx_buf[2];
                latest_cmd.speed = std::min(PWM_CEILING, static_cast<double>(rx_buf[3]));
                latest_cmd.timestamp = now;
                latest_cmd.received_any = true;

                rx_buf.erase(rx_buf.begin(), rx_buf.begin() + PACKET_SIZE);
            }
        }

        // ---- Evaluate active command or 0.5s watchdog timeout ----
        bool active = latest_cmd.received_any && ((now - latest_cmd.timestamp) <= COMMAND_TIMEOUT);
        bool timed_out = latest_cmd.received_any && !active;

        if (timed_out && !was_timed_out) {
            std::printf("⚠ Serial stream timeout (>%.2fs) - braking to stop.\n", COMMAND_TIMEOUT);
            std::fflush(stdout);
        } else if (!timed_out && was_timed_out) {
            std::printf("✓ Serial stream restored.\n");
            std::fflush(stdout);
        }
        was_timed_out = timed_out;

        uint8_t flags = active ? latest_cmd.flags : 0;
        double speed = active ? latest_cmd.speed : 0.0;

        // Brake if explicitly requested OR if the serial stream timed out
        bool braking = ((flags & FLAG_BRAKE) != 0) || timed_out;
        bool fwd = (flags & FLAG_FORWARD) != 0;
        bool rev = (flags & FLAG_REVERSE) != 0;
        bool left = (flags & FLAG_LEFT) != 0;
        bool right = (flags & FLAG_RIGHT) != 0;

        int throttle = 0;
        if (fwd && !rev) throttle = 1;
        else if (rev && !fwd) throttle = -1;

        int steer_dir = 0;
        if (left && !right) steer_dir = -1;
        else if (right && !left) steer_dir = 1;

        double left_target = 0.0;
        double right_target = 0.0;
        double rate = COAST_RATE;

        if (braking) {
            rate = BRAKE_RATE;
        } else if (throttle != 0) {
            rate = ACCEL_RATE;
            double base = throttle * speed;
            left_target = base;
            right_target = base;
            if (steer_dir < 0) left_target = base * TURN_INNER_SCALE;
            else if (steer_dir > 0) right_target = base * TURN_INNER_SCALE;
        } else if (steer_dir != 0) {
            rate = ACCEL_RATE;
            left_target = (steer_dir < 0) ? -speed : speed;
            right_target = (steer_dir < 0) ? speed : -speed;
        }

        // ---- Ramp toward target PWM ----
        double dt = std::min(now - prev, 0.1);
        prev = now;
        left_cmd = slew(left_cmd, left_target, rate * dt);
        right_cmd = slew(right_cmd, right_target, rate * dt);

        for (auto& m : motors) {
            m.set_signed(m.side() == 'L' ? left_cmd : right_cmd);
        }

        // ADDED: telemetry every 20 ms
        if (now - last_tx >= TELEMETRY_DT) {
            // on a fixed 20 ms schedule (incoming commands wake this loop early; "last_tx = now" drifted to ~33 Hz)
            last_tx = (now - last_tx > 5 * TELEMETRY_DT) ? now : last_tx + TELEMETRY_DT;
            send_telemetry(serial_fd, tx_seq++, left_cmd, right_cmd, timed_out, braking);
        }
    }
}

// -----------------------------
// main
// -----------------------------
int main(int argc, char* argv[]) {
    const char* serial_port = (argc > 1) ? argv[1] : "/dev/ttyAMA0";
    int baud_rate = (argc > 2) ? std::atoi(argv[2]) : 115200;

    int serial_fd = -1;
    std::vector<Motor> motors;
    bool gpio_ready = false;

    struct sigaction sa{};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    try {
        serial_fd = open_serial(serial_port, baud_rate);
        std::printf("✓ Opened serial port %s at %d baud\n", serial_port, baud_rate);

        gpioCfgSetInternals(gpioCfgGetInternals() | PI_CFG_NOSIGHANDLER);
        if (gpioInitialise() < 0)
            throw std::runtime_error("pigpio initialisation failed (run with sudo?)");
        gpio_ready = true;

        motors = setup_gpio();

        std::printf("\n4-WHEEL SERIAL CONTROL READY | Ctrl+C to stop\n");
        std::printf("Expecting 5-byte packets: [0xAA, 0xBB, FLAGS, SPEED(0-100), CRC8]\n\n");
        std::fflush(stdout);

        drive_loop(serial_fd, motors);

        if (g_stop) std::printf("\nStopped by user.\n");
    } catch (const std::exception& e) {
        std::printf("\n❌ Error: %s\n", e.what());
    }

    if (serial_fd >= 0) close(serial_fd);
    for (unsigned pin : ENCODER_PINS) if (gpio_ready) gpioSetAlertFuncEx(pin, nullptr, nullptr);  // ADDED
    for (auto& m : motors) m.cleanup();
    if (gpio_ready) gpioTerminate();

    std::printf("✓ Driver GPIO cleanup complete.\n");
    return 0;
}
