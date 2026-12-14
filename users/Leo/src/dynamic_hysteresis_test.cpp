#include <iostream>
#include <fstream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <array>
#include <atomic>
#include <mutex>
#include <cmath>
#include <csignal>
#include <limits>
#include <string>
#include <algorithm>
#include <cstdint>

#include "MyCobotDirect.hpp"
#include "ImuSensor.hpp"
#include "port_discovery.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Q = std::array<double, 4>;
using Angles = mycobot::Angles;

constexpr int N = sensor::NUM_IMUS;
static_assert(N == 4);

constexpr double NaN =
    std::numeric_limits<double>::quiet_NaN();

constexpr double RAD2DEG = 57.29577951308232;

volatile std::sig_atomic_t interrupted = 0;

void on_signal(int) {
    interrupted = 1;
}

// Quaternion normalization
bool normalize(Q& q) {
    double s = 0;

    for (double v : q)
        s += v * v;

    if (!std::isfinite(s) || s < 0.5 || s > 1.5)
        return false;

    for (double& v : q)
        v /= std::sqrt(s);

    return true;
}

// Relative quaternion: inverse(a) * b
Q relative(const Q& a, const Q& b) {
    Q r{
        a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3],
        a[0]*b[1]-a[1]*b[0]-a[2]*b[3]+a[3]*b[2],
        a[0]*b[2]+a[1]*b[3]-a[2]*b[0]-a[3]*b[1],
        a[0]*b[3]-a[1]*b[2]+a[2]*b[1]-a[3]*b[0]
    };

    normalize(r);

    if (r[0] < 0)
        for (double& v : r)
            v = -v;

    return r;
}

// Quaternion to rotation vector (degree)
std::array<double, 3> rotvec(const Q& q) {
    double s = std::hypot(q[1], q[2], q[3]);

    double f =
        (s < 1e-12 ?
         2.0 :
         2.0 * std::atan2(s, q[0]) / s)
        * RAD2DEG;

    return {
        f * q[1],
        f * q[2],
        f * q[3]
    };
}

struct Sample {
    Q raw{};
    uint32_t ts = 0;
    int calib = 0;
    bool valid = false;
};

struct State {
    int speed_cmd = 0;
    int leg = 0;
    int direction = 0;

    double command_time_s = -1;
    double enc_request_time_s = -1;
    double leg_start_deg = 0;

    int trial = 0;
    int joint = 0;
    int phase = 0;

    double test_angle = 0;
    double enc_time = 0;

    uint64_t seq = 0;
    uint64_t attempts = 0;

    bool enc_valid = false;
    bool ref_valid = false;

    Angles enc{};
    Angles target{};
    Angles ref_enc{};

    std::array<Q, N> ref{};
};

int main(int argc, char** argv) {

    // ==========================================
    // 1. Experiment parameters
    // ==========================================


    if (argc < 2 || argc > 3) {
        std::cerr
            << "Usage: dynamic_hysteresis_test "
            << "OUTPUT.csv [max_speed: 10|30|50]\n";
        return 1;
    }

    int max_speed = 50;

    if (argc == 3) {
        std::string arg = argv[2];

        if (arg != "10" &&
            arg != "30" &&
            arg != "50")
            return 1;

        max_speed = std::stoi(arg);
    }

    const int max_angle = 30;
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    const char* names[N] = {
        "ARM",
        "WRIST",
        "BASE",
        "FOREARM"
    };

    const Angles home{};

    int speed = 10;
    constexpr double TOL = 2.0;

    // ==========================================
    // 2. Device discovery
    // ==========================================

    RobotPorts ports = autoDiscoverDevices();

    if (ports.arm_port.empty() ||
        ports.imu_port.empty() ||
        ports.arm_port == ports.imu_port) {

        std::cerr << "Device discovery failed\n";
        return 1;
    }

    mycobot::MyCobotDirect robot;

    if (!robot.Connect(ports.arm_port, B1000000))
        return 1;

    auto near = [&](const Angles& a,
                    const Angles& b) {

        for (int j = 0; j < 6; ++j) {
            if (!std::isfinite(a[j]) ||
                std::abs(a[j] - b[j]) > TOL)
                return false;
        }

        return true;
    };

    // ==========================================
    // 3. Initial safety checks
    // ==========================================

    
    // AUTOMATIC HOMING START

    Angles initial{};

    if (!robot.GetAngles(initial)) {
        std::cerr << "Cannot read initial joint angles\n";
        robot.Disconnect();
        return 1;
    }

    for (int j = 0; j < 6; ++j) {
        if (!std::isfinite(initial[j])) {
            std::cerr << "Invalid initial joint angle\n";
            robot.Disconnect();
            return 1;
        }
    }

    std::cerr << "Current joint angles:\n";

    for (int j = 0; j < 6; ++j) {
        std::cerr
            << "J" << j + 1
            << ": " << initial[j]
            << " deg\n";
    }

    if (!near(initial, home)) {

        std::cerr
            << "\nRobot is not at home.\n"
            << "Check previous abort cause, cables,\n"
            << "workspace and entire homing path.\n"
            << "Confirm motors are powered and ready.\n"
            << "Homing speed: 5\n"
            << "Type HOME to confirm: ";

        std::string home_answer;

        std::cin >> home_answer;

        if (home_answer != "HOME" || interrupted) {
            std::cerr << "Homing cancelled\n";
            robot.Disconnect();
            return 1;
        }

        constexpr int HOME_SPEED = 5;

        std::cerr << "Homing started...\n";

        robot.WriteAngles(home, HOME_SPEED);

        auto home_deadline = Clock::now() + 30s;
        auto last_valid = Clock::now();

        int consecutive = 0;
        bool homed = false;

        while (!interrupted &&
               Clock::now() < home_deadline) {

            Angles current{};

            bool ok = robot.GetAngles(current);

            for (double v : current) {
                if (!std::isfinite(v))
                    ok = false;
            }

            if (ok) {

                last_valid = Clock::now();

                if (near(current, home)) {
                    ++consecutive;
                } else {
                    consecutive = 0;
                }

                if (consecutive >= 3) {
                    initial = current;
                    homed = true;
                    break;
                }

            } else {
                consecutive = 0;
            }

            if (Clock::now() - last_valid > 500ms) {
                std::cerr
                    << "Encoder communication lost\n";
                break;
            }

            std::this_thread::sleep_for(50ms);
        }

        if (!homed || interrupted) {

            robot.StopRobot();

            std::cerr
                << "Homing failed or interrupted.\n"
                << "Experiment aborted.\n";

            robot.Disconnect();

            return 1;
        }

        std::cerr << "Homing completed.\n";

        auto settle_end = Clock::now() + 2s;

        while (!interrupted &&
               Clock::now() < settle_end) {

            if (!robot.GetAngles(initial) ||
                !near(initial, home)) {

                robot.StopRobot();
                robot.Disconnect();

                std::cerr
                    << "Home position unstable\n";

                return 1;
            }

            std::this_thread::sleep_for(50ms);
        }

        if (interrupted) {
            robot.StopRobot();
            robot.Disconnect();
            return 1;
        }

    } else {

        std::cerr << "Robot already at home.\n";
    }

    // AUTOMATIC HOMING END


    std::cerr
        << "Confirm robot already powered/holding,\n"
        << "clear workspace and cable slack,\n"
        << "safe +/-" << max_angle
        << " deg for ALL joints.\n"
        << "Type YES: ";

    std::cerr
        << "\nMaximum speed command: "
        << max_speed
        << " (confirm safe for all joints)."
        << " Type YES: ";

    std::string answer;
    std::cin >> answer;

    if (answer != "YES" || interrupted)
        return 1;

    // Do not automatically change motor power.

    std::ifstream existing(argv[1]);

    if (existing.good()) {
        std::cerr
            << "Output already exists; "
            << "choose another name\n";
        return 1;
    }

    std::ofstream out(argv[1]);

    if (!out)
        return 1;

    // ==========================================
    // 4. Initialize IMUs
    // ==========================================

    sensor::ImuMultiplexer imu(
        ports.imu_port,
        B500000
    );

    imu.Start();

    auto read_imu = [&](int i) {

        auto& s = imu.imu_array[i];

        Sample a;

        auto before = s.GetTimestamp();

        a.raw = s.GetRawQuaternion();
        a.calib = int(s.GetCalibration());
        a.ts = s.GetTimestamp();

        Q q = a.raw;

        a.valid =
            before == a.ts &&
            a.ts != 0 &&
            normalize(q);

        return a;
    };

    auto deadline = Clock::now() + 15s;

    std::array<uint32_t, N> initial_ts{};

    for (int i = 0; i < N; ++i)
        initial_ts[i] =
            imu.imu_array[i].GetTimestamp();

    bool ready = false;

    while (!interrupted &&
           Clock::now() < deadline) {

        ready = true;

        for (int i = 0; i < N; ++i) {
            auto a = read_imu(i);

            ready &= a.valid &&
                     a.ts != initial_ts[i];
        }

        if (ready)
            break;

        std::this_thread::sleep_for(20ms);
    }

    if (!ready || interrupted) {

        std::cerr
            << "IMUs not ready; "
            << "no motion commanded\n";

        robot.Disconnect();
        imu.Stop();

        return 1;
    }

    if (!robot.GetAngles(initial) ||
        !near(initial, home)) {

        std::cerr << "Home check failed\n";

        robot.Disconnect();
        imu.Stop();

        return 1;
    }

    std::cerr << "All sensors ready.\n";

    // ==========================================
    // 5. Shared experiment state
    // ==========================================

    std::mutex mutex;

    State st;

    st.enc = initial;
    st.target = home;

    std::atomic<bool> running{true};
    std::atomic<bool> fault{false};

    auto start = Clock::now();

    auto elapsed = [&] {
        return std::chrono::duration<double>(
            Clock::now() - start
        ).count();
    };

    // ==========================================
    // 6. CSV header
    // ==========================================

    out
        << "time_s,trial_id,joint,test_angle_deg,"
        << "phase,enc_time_s,enc_age_ms,enc_seq,enc_attempts,enc_valid,ref_valid,speed_cmd,leg,direction,command_time_s,enc_request_time_s,leg_start_deg";

    for (int j = 1; j <= 6; ++j)
        out << ",J" << j << "_enc";

    for (int j = 1; j <= 6; ++j)
        out << ",J" << j << "_target";

    for (int j = 1; j <= 6; ++j)
        out << ",J" << j << "_ref";

    for (auto n : names) {

        for (auto suffix : {
            "_raw_w",
            "_raw_x",
            "_raw_y",
            "_raw_z",
            "_ref_w",
            "_ref_x",
            "_ref_y",
            "_ref_z",
            "_rel_w",
            "_rel_x",
            "_rel_y",
            "_rel_z",
            "_rot_x_deg",
            "_rot_y_deg",
            "_rot_z_deg",
            "_angle_deg",
            "_ts",
            "_fresh",
            "_age_ms",
            "_calib",
            "_valid"
        }) {
            out << ',' << n << suffix;
        }
    }

    out << '\n'
        << std::fixed
        << std::setprecision(9);

    // ==========================================
    // 7. CSV logger: target 50 Hz
    // ==========================================

    std::thread logger([&] {

        auto next = Clock::now();

        std::array<uint32_t, N> last{};

        std::array<Clock::time_point, N> updated;

        updated.fill(next);

        size_t rows = 0;

        while (running) {

            State s;

            {
                std::lock_guard<std::mutex>
                    lock(mutex);

                s = st;
            }

            double t = elapsed();
            auto now = Clock::now();

            double age =
                s.seq ?
                (t - s.enc_time) * 1000 :
                NaN;

            bool ev =
                s.enc_valid &&
                s.seq &&
                age <= 500;

            out
                << t << ','
                << s.trial << ','
                << s.joint << ','
                << s.test_angle << ','
                << s.phase << ','
                << s.enc_time << ','
                << age << ','
                << s.seq << ','
                << s.attempts << ','
                << ev << ','
                << s.ref_valid
        << ',' << s.speed_cmd
        << ',' << s.leg
        << ',' << s.direction
        << ',' << s.command_time_s
        << ',' << s.enc_request_time_s
        << ',' << s.leg_start_deg;

            for (double v : s.enc)
                out << ',' << (ev ? v : NaN);

            for (double v : s.target)
                out << ',' << v;

            for (double v : s.ref_enc)
                out << ','
                    << (s.ref_valid ? v : NaN);

            for (int i = 0; i < N; ++i) {

                auto a = read_imu(i);

                Q q = a.raw;

                bool fresh =
                    a.valid &&
                    a.ts != last[i];

                if (fresh) {
                    last[i] = a.ts;
                    updated[i] = now;
                }

                double ms =
                    std::chrono::duration<
                        double, std::milli
                    >(now - updated[i]).count();

                bool valid =
                    a.valid && ms <= 500;

                if (ms > 500 ||
                    (a.ts && !normalize(q)))
                    fault = true;

                Q r{NaN, NaN, NaN, NaN};

                std::array<double, 3> v{
                    NaN, NaN, NaN
                };

                if (valid && s.ref_valid) {

                    r = relative(s.ref[i], q);

                    v = rotvec(r);
                }

                for (double x : a.raw)
                    out << ',' << x;

                for (double x : s.ref[i])
                    out << ','
                        << (s.ref_valid ? x : NaN);

                for (double x : r)
                    out << ',' << x;

                for (double x : v)
                    out << ',' << x;

                out
                    << ','
                    << std::hypot(v[0],v[1],v[2])
                    << ',' << a.ts
                    << ',' << fresh
                    << ',' << ms
                    << ',' << a.calib
                    << ',' << valid;
            }

            out << '\n';

            if (++rows % 50 == 0)
                out.flush();

            if (!out)
                fault = true;

            next += 20ms;

            if (next < Clock::now())
                next = Clock::now();

            std::this_thread::sleep_until(next);
        }
    });

    // ==========================================
    // 8. Encoder sampling: target 20 Hz
    // ==========================================

    auto last_enc = Clock::now();

    auto healthy = [&] {

        return
            !interrupted &&
            !fault.load() &&
            Clock::now() - last_enc < 500ms;
    };

    auto read_enc = [&] {

        Angles a{};

        double request_time = elapsed();
        bool ok = robot.GetAngles(a);

        for (double v : a) {
            if (!std::isfinite(v))
                ok = false;
        }

        auto now = Clock::now();

        double t = elapsed();

        {
            std::lock_guard<std::mutex>
                lock(mutex);

            ++st.attempts;

            st.enc_valid = ok;

            if (ok) {
        st.enc_request_time_s = request_time;
        st.enc = a;
                st.enc_time = t;
                ++st.seq;
            }
        }

        if (ok)
            last_enc = now;

        return ok;
    };

    auto tick = [](Clock::time_point& next) {

        next += 50ms;

        if (next < Clock::now())
            next = Clock::now();

        std::this_thread::sleep_until(next);
    };

    // ==========================================
    // 9. Experiment phase control
    // ==========================================

    auto set_phase = [&](int p,
                         const Angles& target) {

        std::lock_guard<std::mutex>
            lock(mutex);

        st.phase = p;
        st.target = target;
    };

    // ==========================================
    // 10. Hold target position
    // ==========================================

    auto hold = [&](
        std::chrono::milliseconds duration,
        const Angles& target
    ) {

        auto end = Clock::now() + duration;
        auto next = Clock::now();

        while (Clock::now() < end &&
               healthy()) {

            if (read_enc() &&
                !near(st.enc, target)) {

                std::cerr
                    << "Position left tolerance "
                    << "during hold\n";

                return false;
            }

            tick(next);
        }

        return
            healthy() &&
            read_enc() &&
            near(st.enc, target);
    };

    // ==========================================
    // 11. Move to target
    // ==========================================

    auto move = [&](const Angles& target) {

        if (!healthy())
            return false;

        {
        std::lock_guard<std::mutex> lock(mutex);

        st.command_time_s = elapsed();
        st.phase = 1;
    }

    robot.WriteAngles(target, speed);

        auto end = Clock::now() + 15s;
        auto next = Clock::now();

        int consecutive = 0;

        while (Clock::now() < end &&
               healthy()) {

            if (read_enc()) {

                // Non-target joint safety check
                for (int j = 0; j < 6; ++j) {

                    if (j != st.joint - 1 &&
                        std::abs(st.enc[j]) > 3.0) {

                        std::cerr
                            << "Unexpected movement "
                            << "of J" << j+1 << '\n';

                        return false;
                    }
                }

                // Require three valid readings
                if (std::abs(st.enc[st.joint - 1])
                    > 35.0) {

        std::cerr
            << "Joint exceeded test envelope\n";

        return false;
    }

    if (near(st.enc, target)) {
        if (++consecutive >= 3)
                        return true;

                } else {
                    consecutive = 0;
                }

            } else {
                consecutive = 0;
            }

            tick(next);
        }

        return false;
    };

    // ==========================================
    // 12. Capture reference for each trial
    // ==========================================

    auto reference = [&](
        int trial,
        int j,
        double angle
    ) {

        std::array<Q, N> ref{};

        std::array<uint32_t, N> before{};

        for (int i = 0; i < N; ++i)
            before[i] =
                imu.imu_array[i].GetTimestamp();

        auto end = Clock::now() + 500ms;
        auto next = Clock::now();

        while (healthy() &&
               Clock::now() < end) {

            bool ok = true;

            for (int i = 0; i < N; ++i) {

                auto a = read_imu(i);

                ref[i] = a.raw;

                ok &=
                    a.valid &&
                    a.ts != before[i] &&
                    normalize(ref[i]);
            }

            if (ok &&
                read_enc() &&
                near(st.enc, home)) {

                std::lock_guard<std::mutex>
                    lock(mutex);

                st.trial = trial;
                st.joint = j;
                st.test_angle = angle;
                st.phase = 0;
                st.target = home;

                st.ref = ref;
                st.ref_enc = st.enc;
                st.ref_valid = true;

                return true;
            }

            tick(next);
        }

        return false;
    };

    // ==========================================
    // 13. Main experiment
    // ==========================================

    std::cerr
        << "Initial stationary recording: 2 s\n";


    bool success = hold(2000ms, home);

    int trial = 0;

    const std::array<double, 9> targets{
         30,
         15,
          0,
        -15,
        -30,
        -15,
          0,
         15,
          0
    };

    // Test J1 through J6
    for (int j = 1; j <= 6 && success; ++j) {

        // Test speed commands 10, 30, 50
        for (int v : {10, 30, 50}) {

            if (!success)
                break;

            if (v > max_speed)
                continue;

            speed = v;

            ++trial;

            std::cerr
                << "Sequence " << trial
                << ": J" << j
                << " speed " << speed
                << '\n';

            // Common home reference
            if (!reference(trial, j, 0.0)) {
                success = false;
                break;
            }

            {
                std::lock_guard<std::mutex>
                    lock(mutex);

                st.speed_cmd = speed;
                st.leg = 0;
                st.direction = 0;
                st.command_time_s = -1;

                st.leg_start_deg =
                    st.enc[j - 1];
            }

            // Initial stationary recording
            if (!hold(1000ms, home)) {
                success = false;
                break;
            }

            double previous = 0;

            // Execute nine movement legs
            for (size_t k = 0;
                 k < targets.size();
                 ++k) {

                double angle = targets[k];

                Angles target = home;

                target[j - 1] = angle;

                if (!healthy() || !read_enc()) {
                    success = false;
                    break;
                }

                {
                    std::lock_guard<std::mutex>
                        lock(mutex);

                    st.leg = int(k) + 1;

                    st.test_angle = angle;

                    st.direction =
                        angle > previous ? 1 : -1;

                    st.leg_start_deg =
                        st.enc[j - 1];

                    st.target = target;
                    st.phase = 0;
                    st.command_time_s = -1;
                }

                std::cerr
                    << "  Leg " << k + 1
                    << "/9: " << previous
                    << " -> " << angle
                    << " deg\n";

                // Phase 1: moving
                if (!move(target)) {
                    success = false;
                    break;
                }

                // Phase 2: stationary hold
                set_phase(2, target);

                if (!hold(3000ms, target)) {
                    success = false;
                    break;
                }

                previous = angle;
            }
        }
    }


    success = success && healthy();

    robot.StopRobot();

    running = false;

    logger.join();

    out.flush();

    success = success && bool(out);

    out.close();

    robot.Disconnect();

    std::cerr
        << (success ?
            "Test completed" :
            "Test aborted: inspect pose; "
            "no automatic return")
        << "\nCSV closed: "
        << argv[1]
        << '\n';

    imu.Stop();

    return success ? 0 : 1;
}
