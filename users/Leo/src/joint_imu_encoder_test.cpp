
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <array>
#include <algorithm>
#include <mutex>
#include <limits>
#include <string>

#include "MyCobotDirect.hpp"
#include "ImuSensor.hpp"
#include "port_discovery.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Quaternion = std::array<double, 4>;

volatile std::sig_atomic_t interrupted = 0;

void signal_handler(int) {
    interrupted = 1;
}

// Quaternion normalization and validation
bool normalize(Quaternion& q) {
    double norm2 = 0.0;

    for (double v : q)
        norm2 += v * v;

    if (!std::isfinite(norm2) ||
        norm2 < 0.5 || norm2 > 1.5)
        return false;

    double norm = std::sqrt(norm2);

    for (double& v : q)
        v /= norm;

    return true;
}

// Hamilton product
Quaternion multiply(const Quaternion& a,
                    const Quaternion& b) {
    return {
        a[0]*b[0] - a[1]*b[1]
        - a[2]*b[2] - a[3]*b[3],

        a[0]*b[1] + a[1]*b[0]
        + a[2]*b[3] - a[3]*b[2],

        a[0]*b[2] - a[1]*b[3]
        + a[2]*b[0] + a[3]*b[1],

        a[0]*b[3] + a[1]*b[2]
        - a[2]*b[1] + a[3]*b[0]
    };
}

// Relative quaternion: inverse(q0) * q
Quaternion relative(const Quaternion& q0,
                    const Quaternion& q) {
    Quaternion inv = {
        q0[0], -q0[1], -q0[2], -q0[3]
    };

    Quaternion r = multiply(inv, q);
    normalize(r);

    // q and -q represent the same rotation
    if (r[0] < 0.0)
        for (double& v : r) v = -v;

    return r;
}

// Shortest rotation angle in degrees
double rotation_angle(const Quaternion& q) {
    double w = std::clamp(
        std::abs(q[0]), 0.0, 1.0
    );

    return 2.0 * std::acos(w)
           * 180.0 / M_PI;
}

// Shared encoder snapshot
struct EncoderState {
    mycobot::Angles angles{};
    mycobot::Angles target{};
    double timestamp = 0.0;
    uint64_t sequence = 0;
    bool valid = false;
    int joint = 0;
    int phase = 0;
};

int main() {
    constexpr int SPEED = 10;
    constexpr double ANGLE = 30.0;
    constexpr double TOL = 1.5;

    constexpr int N = sensor::NUM_IMUS;
    static_assert(N == 4);

    const char* names[N] = {
        "ARM", "WRIST", "BASE", "FOREARM"
    };

    const double NaN =
        std::numeric_limits<double>::quiet_NaN();

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // =========================================
    // 1. Discover devices
    // =========================================

    RobotPorts ports = autoDiscoverDevices();

    if (ports.arm_port.empty() ||
        ports.imu_port.empty()) {
        std::cerr << "Device discovery failed.\n";
        return 1;
    }

    sensor::ImuMultiplexer imu(
        ports.imu_port, B500000
    );

    imu.Start();

    mycobot::MyCobotDirect robot;

    if (!robot.Connect(ports.arm_port, B1000000)) {
        std::cerr << "Robot connection failed.\n";
        imu.Stop();
        return 1;
    }

    const mycobot::Angles home = {0,0,0,0,0,0};

    auto within_target = [&](const mycobot::Angles& a,
                             const mycobot::Angles& b) {
        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(a[i]) ||
                std::abs(a[i] - b[i]) > TOL)
                return false;
        }
        return true;
    };

    mycobot::Angles initial_enc{};

    if (!robot.GetAngles(initial_enc) ||
        !within_target(initial_enc, home)) {
        std::cerr << "Robot must be at home.\n";
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    std::cerr << "Clear workspace. "
              << "Type YES to start: ";

    std::string answer;
    std::cin >> answer;

    if (answer != "YES" || interrupted) {
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    robot.PowerOn();

    // =========================================
    // 2. Wait for valid data from all four IMUs
    // =========================================

    std::array<Quaternion, N> q0{};
    bool ready = false;

    auto deadline = Clock::now() + 15s;
    uint32_t prev_ts =
        imu.imu_array[0].GetTimestamp();

    while (!interrupted && Clock::now() < deadline) {
        uint32_t ts =
            imu.imu_array[0].GetTimestamp();

        if (ts != 0 && ts != prev_ts) {
            ready = true;

            for (int i = 0; i < N; ++i) {
                auto& s = imu.imu_array[i];

                q0[i] = s.GetRawQuaternion();

                if (s.GetTimestamp() == 0 ||
                    !normalize(q0[i])) {
                    ready = false;
                }
            }

            if (ready) break;
        }

        prev_ts = ts;
        std::this_thread::sleep_for(20ms);
    }

    if (!ready || interrupted ||
        !robot.GetAngles(initial_enc) ||
        !within_target(initial_enc, home)) {
        std::cerr << "Initial state invalid.\n";
        robot.StopRobot();
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    std::cerr << "Four IMUs ready.\n";
    std::cerr << "Reference quaternions saved.\n";

    // =========================================
    // 3. Shared state
    // =========================================

    std::mutex state_mutex;
    EncoderState state;

    state.angles = initial_enc;
    state.target = home;
    state.valid = true;
    state.sequence = 1;

    std::atomic<bool> running{true};
    std::atomic<bool> imu_fault{false};

    const auto start = Clock::now();

    auto elapsed = [&]() {
        return std::chrono::duration<double>(
            Clock::now() - start
        ).count();
    };

    auto healthy = [&]() {
        return !interrupted && !imu_fault.load();
    };

    // =========================================
    // 4. CSV header
    // =========================================

    std::cout << "time_s,joint,phase"
              << ",enc_time_s,enc_age_ms"
              << ",enc_seq,enc_valid";

    for (int i = 1; i <= 6; ++i)
        std::cout << ",J" << i << "_enc";

    for (int i = 1; i <= 6; ++i)
        std::cout << ",J" << i << "_target";

    for (int i = 0; i < N; ++i) {
        const char* n = names[i];

        std::cout
            << "," << n << "_raw_w"
            << "," << n << "_raw_x"
            << "," << n << "_raw_y"
            << "," << n << "_raw_z"
            << "," << n << "_rel_w"
            << "," << n << "_rel_x"
            << "," << n << "_rel_y"
            << "," << n << "_rel_z"
            << "," << n << "_angle_deg"
            << "," << n << "_ts"
            << "," << n << "_calib"
            << "," << n << "_valid";
    }

    std::cout << std::endl;

    // =========================================
    // 5. IMU and encoder logger (50 Hz)
    // =========================================

    std::thread logger([&]() {
        auto next = Clock::now();

        uint32_t last_ts =
            imu.imu_array[0].GetTimestamp();

        auto last_fresh = Clock::now();

        while (running) {
            auto now = Clock::now();
            double t = elapsed();

            EncoderState snapshot;

            {
                std::lock_guard<std::mutex>
                    lock(state_mutex);
                snapshot = state;
            }

            double age_ms =
                (t - snapshot.timestamp) * 1000.0;

            uint32_t ts =
                imu.imu_array[0].GetTimestamp();

            if (ts != last_ts) {
                last_ts = ts;
                last_fresh = now;
            }

            bool stream_ok =
                now - last_fresh <= 500ms;

            if (!stream_ok)
                imu_fault = true;

            std::cout << std::fixed
                      << std::setprecision(6)
                      << t
                      << "," << snapshot.joint
                      << "," << snapshot.phase
                      << "," << snapshot.timestamp
                      << "," << age_ms
                      << "," << snapshot.sequence
                      << "," << snapshot.valid;

            // Actual encoder angles
            for (double a : snapshot.angles)
                std::cout << ","
                          << (snapshot.valid ? a : NaN);

            // Target angles
            for (double a : snapshot.target)
                std::cout << "," << a;

            // Four IMUs
            for (int i = 0; i < N; ++i) {
                auto& s = imu.imu_array[i];

                Quaternion raw = s.GetRawQuaternion();
                Quaternion q = raw;

                bool valid = normalize(q) && stream_ok;

                Quaternion rel = {
                    NaN, NaN, NaN, NaN
                };

                double angle = NaN;

                if (valid) {
                    rel = relative(q0[i], q);
                    angle = rotation_angle(rel);
                } else {
                    imu_fault = true;
                }

                // Raw quaternion
                for (double v : raw)
                    std::cout << "," << v;

                // Relative quaternion
                for (double v : rel)
                    std::cout << "," << v;

                std::cout
                    << "," << angle
                    << "," << s.GetTimestamp()
                    << "," << int(s.GetCalibration())
                    << "," << valid;
            }

            std::cout << std::endl;

            next += 20ms;

            if (next < Clock::now())
                next = Clock::now();

            std::this_thread::sleep_until(next);
        }
    });

    // =========================================
    // 6. Read actual encoder angles
    // =========================================

    auto last_enc_ok = Clock::now();

    auto read_encoders = [&]() {
        mycobot::Angles actual{};

        bool valid = robot.GetAngles(actual);

        for (double a : actual)
            if (!std::isfinite(a)) valid = false;

        {
            std::lock_guard<std::mutex>
                lock(state_mutex);

            state.valid = valid;

            if (valid) {
                state.angles = actual;
                state.timestamp = elapsed();
                ++state.sequence;
            }
        }

        if (valid)
            last_enc_ok = Clock::now();

        return valid;
    };

    auto encoder_healthy = [&]() {
        return Clock::now() - last_enc_ok < 500ms;
    };

    auto set_phase = [&](int joint, int phase,
                         const mycobot::Angles& target) {
        std::lock_guard<std::mutex>
            lock(state_mutex);

        state.joint = joint;
        state.phase = phase;
        state.target = target;
    };

    // =========================================
    // 7. Hold position while reading encoders
    // =========================================

    auto hold = [&](int duration_ms) {
        auto end = Clock::now() +
            std::chrono::milliseconds(duration_ms);

        auto next = Clock::now();

        while (Clock::now() < end) {
            if (!healthy()) return false;

            read_encoders();

            if (!encoder_healthy())
                return false;

            next += 50ms;

            if (next < Clock::now())
                next = Clock::now();

            std::this_thread::sleep_until(next);
        }

        return healthy();
    };

    // =========================================
    // 8. Move and verify position
    // =========================================

    auto move = [&](const mycobot::Angles& target) {
        if (!healthy() || !encoder_healthy())
            return false;

        robot.WriteAngles(target, SPEED);

        auto limit = Clock::now() + 15s;
        auto next = Clock::now();

        int consecutive = 0;

        while (healthy() && Clock::now() < limit) {
            bool valid = read_encoders();

            if (!encoder_healthy())
                return false;

            bool reached = false;

            {
                std::lock_guard<std::mutex>
                    lock(state_mutex);

                reached = valid &&
                    within_target(state.angles, target);
            }

            if (reached) {
                if (++consecutive >= 3)
                    return true;
            } else {
                consecutive = 0;
            }

            next += 50ms;

            if (next < Clock::now())
                next = Clock::now();

            std::this_thread::sleep_until(next);
        }

        return false;
    };

    // =========================================
    // 9. Same motion sequence as previous test
    // =========================================

    set_phase(0, 0, home);

    bool success = hold(2000);

    for (int j = 0; j < 6 && success; ++j) {
        std::cerr << "Testing J" << j + 1 << "\n";

        mycobot::Angles target = home;
        target[j] = ANGLE;

        // Move to +30 degrees
        set_phase(j + 1, 1, target);

        if (!move(target)) {
            success = false;
            break;
        }

        // Hold at +30 degrees
        set_phase(j + 1, 2, target);

        if (!hold(2000)) {
            success = false;
            break;
        }

        // Return to home
        set_phase(j + 1, 3, home);

        if (!move(home)) {
            success = false;
            break;
        }

        // Hold at home
        set_phase(j + 1, 4, home);

        success = hold(2000);
    }

    // =========================================
    // 10. Stop and clean up
    // =========================================

    success = success && healthy();

    robot.StopRobot();

    running = false;
    logger.join();

    robot.Disconnect();

    std::cerr << (success ?
        "Test completed.\n" :
        "Test aborted. Check robot position.\n");

    imu.Stop();

    return success ? 0 : 1;
}
