
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <atomic>
#include <cmath>
#include <csignal>
#include <array>
#include <algorithm>
#include <mutex>
#include <limits>
#include <string>
#include <cstdint>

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

// Quaternion normalization
bool normalize(Quaternion& q) {
    double norm2 = 0.0;

    for (double v : q)
        norm2 += v * v;

    if (!std::isfinite(norm2) ||
        norm2 < 0.5 || norm2 > 1.5)
        return false;

    for (double& v : q)
        v /= std::sqrt(norm2);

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

// Relative orientation
Quaternion relative(const Quaternion& q0,
                    const Quaternion& q) {
    Quaternion inv = {
        q0[0], -q0[1], -q0[2], -q0[3]
    };

    Quaternion r = multiply(inv, q);
    normalize(r);

    // Remove quaternion sign ambiguity
    if (r[0] < 0.0)
        for (double& v : r) v = -v;

    return r;
}

// Quaternion logarithm:
// 3D rotation vector in degrees
std::array<double, 3>
rotation_vector(const Quaternion& q) {
    double s = std::sqrt(
        q[1]*q[1] +
        q[2]*q[2] +
        q[3]*q[3]
    );

    constexpr double RAD_TO_DEG =
        57.29577951308232;

    double factor;

    if (s < 1e-12) {
        factor = 2.0 * RAD_TO_DEG;
    } else {
        double theta = 2.0 * std::atan2(
            s, q[0]
        );

        factor = theta / s * RAD_TO_DEG;
    }

    return {
        q[1] * factor,
        q[2] * factor,
        q[3] * factor
    };
}

struct EncoderState {
    mycobot::Angles angles{};
    double timestamp = 0.0;
    uint64_t sequence = 0;
    bool valid = false;
};

int main(int argc, char** argv) {

    // Default experiment duration: 30 minutes
    double duration_s = 900.0;

    if (argc > 1) {
        try {
            duration_s = std::stod(argv[1]);
        } catch (...) {
            std::cerr << "Invalid duration.\n";
            return 1;
        }
    }

    if (!std::isfinite(duration_s) ||
        duration_s <= 0.0) {
        std::cerr << "Invalid duration.\n";
        return 1;
    }

    constexpr int N = sensor::NUM_IMUS;
    static_assert(N == 4);

    const char* names[N] = {
        "ARM", "WRIST", "BASE", "FOREARM"
    };

    const double NaN =
        std::numeric_limits<double>::quiet_NaN();

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // =====================================
    // 1. Connect devices
    // =====================================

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

    if (!robot.Connect(
            ports.arm_port, B1000000)) {
        std::cerr << "Robot connection failed.\n";
        imu.Stop();
        return 1;
    }

    // No PowerOn(), PowerOff() or WriteAngles()

    // =====================================
    // 2. Wait for valid IMU data
    // =====================================

    std::array<Quaternion, N> q0{};

    bool ready = false;

    auto deadline = Clock::now() + 15s;

    uint32_t previous =
        imu.imu_array[0].GetTimestamp();

    while (!interrupted &&
           Clock::now() < deadline) {

        uint32_t ts =
            imu.imu_array[0].GetTimestamp();

        if (ts != 0 && ts != previous) {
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

        previous = ts;

        std::this_thread::sleep_for(20ms);
    }

    if (!ready || interrupted) {
        std::cerr << "Four IMUs not ready.\n";
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    // Verify encoder communication
    mycobot::Angles initial_angles{};

    if (!robot.GetAngles(initial_angles)) {
        std::cerr << "Encoder read failed.\n";
        robot.Disconnect();
        imu.Stop();
        return 1;
    }

    std::cerr << "All sensors ready.\n";
    std::cerr << "Keep the robot stationary.\n";
    std::cerr << "Duration: "
              << duration_s << " seconds.\n";

    // =====================================
    // 3. Shared state
    // =====================================

    std::mutex encoder_mutex;
    EncoderState encoder;

    encoder.angles = initial_angles;

    std::atomic<bool> running{true};

    const auto start = Clock::now();

    auto elapsed = [&]() {
        return std::chrono::duration<double>(
            Clock::now() - start
        ).count();
    };

    // =====================================
    // 4. Encoder reader: target 20 Hz
    // =====================================

    std::thread encoder_thread([&]() {

        auto next = Clock::now();

        while (running) {

            mycobot::Angles actual{};

            bool valid = robot.GetAngles(actual);

            for (double a : actual)
                if (!std::isfinite(a))
                    valid = false;

            double ts = elapsed();

            {
                std::lock_guard<std::mutex>
                    lock(encoder_mutex);

                encoder.valid = valid;

                if (valid) {
                    encoder.angles = actual;
                    encoder.timestamp = ts;
                    ++encoder.sequence;
                }
            }

            next += 50ms;

            if (next < Clock::now())
                next = Clock::now();

            std::this_thread::sleep_until(next);
        }
    });

    // =====================================
    // 5. CSV header
    // =====================================

    std::cout
        << "time_s"
        << ",enc_time_s"
        << ",enc_age_ms"
        << ",enc_seq"
        << ",enc_valid";

    for (int j = 1; j <= 6; ++j)
        std::cout << ",J" << j << "_enc";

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

            << "," << n << "_rot_x_deg"
            << "," << n << "_rot_y_deg"
            << "," << n << "_rot_z_deg"
            << "," << n << "_angle_deg"

            << "," << n << "_acc_x"
            << "," << n << "_acc_y"
            << "," << n << "_acc_z"

            << "," << n << "_ts"
            << "," << n << "_fresh"
            << "," << n << "_age_ms"
            << "," << n << "_calib"
            << "," << n << "_valid";
    }

    std::cout << "\n";

    // =====================================
    // 6. IMU logger: target 50 Hz
    // =====================================

    std::array<uint32_t, N> last_ts{};
    std::array<Clock::time_point, N> last_update{};

    for (int i = 0; i < N; ++i) {
        last_ts[i] =
            imu.imu_array[i].GetTimestamp();

        last_update[i] = Clock::now();
    }

    auto next = Clock::now();
    int last_progress = -1;

    while (!interrupted &&
           elapsed() < duration_s) {

        auto now = Clock::now();

        EncoderState enc;

        {
            std::lock_guard<std::mutex>
                lock(encoder_mutex);

            enc = encoder;
        }

        double t = elapsed();

        double enc_age = enc.sequence > 0 ?
            (t - enc.timestamp) * 1000.0 : NaN;

        bool enc_valid =
            enc.valid &&
            enc.sequence > 0 &&
            enc_age <= 500.0;

        std::cout << std::fixed
                  << std::setprecision(9)
                  << t
                  << "," << enc.timestamp
                  << "," << enc_age
                  << "," << enc.sequence
                  << "," << enc_valid;

        // Six encoder angles
        for (double a : enc.angles) {
            std::cout << ","
                      << (enc_valid ? a : NaN);
        }

        // Four IMUs
        for (int i = 0; i < N; ++i) {

            auto& s = imu.imu_array[i];

            Quaternion raw = s.GetRawQuaternion();
            Quaternion q = raw;

            uint32_t ts = s.GetTimestamp();

            bool fresh = ts != last_ts[i];

            if (fresh) {
                last_ts[i] = ts;
                last_update[i] = now;
            }

            double age_ms =
                std::chrono::duration<double,
                    std::milli>(
                        now - last_update[i]
                    ).count();

            bool valid =
                normalize(q) &&
                ts != 0 &&
                age_ms <= 500.0;

            Quaternion rel = {
                NaN, NaN, NaN, NaN
            };

            std::array<double, 3> rot = {
                NaN, NaN, NaN
            };

            double angle = NaN;

            if (valid) {

                rel = relative(q0[i], q);

                rot = rotation_vector(rel);

                angle = std::sqrt(
                    rot[0]*rot[0] +
                    rot[1]*rot[1] +
                    rot[2]*rot[2]
                );
            }

            // Raw quaternion
            for (double v : raw)
                std::cout << "," << v;

            // Relative quaternion
            for (double v : rel)
                std::cout << "," << v;

            // Signed 3D rotation vector
            for (double v : rot)
                std::cout << "," << v;

            // Total orientation deviation
            std::cout << "," << angle;

            // Linear acceleration
            std::cout
                << "," << s.GetAccelX()
                << "," << s.GetAccelY()
                << "," << s.GetAccelZ();

            // Data quality
            std::cout
                << "," << ts
                << "," << fresh
                << "," << age_ms
                << "," << int(s.GetCalibration())
                << "," << valid;
        }

        std::cout << "\n";

        // Progress report every 30 seconds
        int progress = static_cast<int>(t) / 30;

        if (progress != last_progress) {

            last_progress = progress;

            std::cerr
                << "Recording: "
                << static_cast<int>(t)
                << " / "
                << duration_s
                << " s\n";

            std::cout.flush();
        }

        next += 20ms;

        if (next < Clock::now())
            next = Clock::now();

        std::this_thread::sleep_until(next);
    }

    // =====================================
    // 7. Cleanup
    // =====================================

    running = false;

    encoder_thread.join();

    robot.Disconnect();

    std::cout.flush();

    std::cerr << (interrupted ?
        "Recording interrupted.\n" :
        "Recording completed.\n");

    imu.Stop();

    return 0;
}
