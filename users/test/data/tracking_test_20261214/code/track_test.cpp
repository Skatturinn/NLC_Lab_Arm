// track_test.cpp : PID vs secant tracking test (the Gazebo test of mycobot_system_tests, redone on our arm).
//
// Same chain as the ROS test:
//   trajectory_generator.py  end-effector target: hold orientation, z = z0 - A + A cos(2 pi t / 10 s)   (20 Hz)
//   ik_streamer_node         IK -> joint setpoints                                                      (20 Hz)
//   pid.cpp / secant.cpp     controller -> joint velocities u [rad/s], clamped +-1.5;
//                            command = command + u * Ts, Ts = 0.1 s                                     (10 Hz)
//   forward_position_controller -> here: SendAngleCommand(command, speed 10)
// Controllers: nlc_cpp_lib/controllers.hpp, unchanged, same gains as pid.cpp (K 0.5, Ti 0, Td 0.075, N 10, b 1,
// Tt 0.5, Ts 0.1) and secant.cpp (eta 0.1).
//
// Differences from the Gazebo test (our arm): IK is ours (damped least squares on the RobotInterface DH model);
// the start pose is bent, (0, 15, -30, 15, 0, 0) deg, and A = 10 mm (80 mm down with the tool orientation held
// would need J3 past 100 deg on this arm); move-in / move-out are 5 s cosine blends in joint space (home is a
// singular pose for position IK). Measurement fed to the controller: EKF link angle (default), motor angle or encoder.
//
// Usage: track_test --sim|--arm --ctrl pid|secant [--runs N] [--amp M] [--feedback link|motor|enc] [--out file.csv]
//   --sim: simulated arm (servo model below); --arm: the real arm through RobotInterface (moves it, speed 10).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include "RobotInterface.hpp"
#include "nlc_cpp_lib/controllers.hpp"

static std::atomic<bool> g_stop{false};
static void on_sigint(int) { g_stop = true; }
static constexpr double kD2R = M_PI / 180.0, kR2D = 180.0 / M_PI;
using Vec6 = Eigen::Matrix<double, 6, 1>;

// ---------------- IK: damped least squares on our DH model, warm-started --------------------------------------
static Eigen::Matrix<double, 6, 1> PoseError(const Eigen::Matrix4d& T, const Eigen::Matrix4d& Tg) {
    Eigen::Matrix<double, 6, 1> e;
    e.head<3>() = Tg.block<3, 1>(0, 3) - T.block<3, 1>(0, 3);
    const Eigen::Matrix3d R = Tg.block<3, 3>(0, 0) * T.block<3, 3>(0, 0).transpose();
    e.tail<3>() = 0.5 * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
    return e;
}
static Vec6 Ik(const Eigen::Matrix4d& Tg, Vec6 q_deg) {
    for (int it = 0; it < 30; ++it) {
        const Eigen::Matrix4d T = ForwardKinematics(q_deg);
        const auto e = PoseError(T, Tg);
        if (e.norm() < 1e-10) break;
        Eigen::Matrix<double, 6, 6> J;
        for (int i = 0; i < 6; ++i) {
            Vec6 dq = q_deg; dq(i) += 1e-4;
            J.col(i) = (PoseError(T, Tg) - PoseError(ForwardKinematics(dq), Tg)) / (1e-4 * kD2R);
        }
        q_deg += kR2D * (J.transpose() * J + 1e-6 * Eigen::Matrix<double, 6, 6>::Identity()).ldlt().solve(J.transpose() * e);
    }
    return q_deg;
}

// ---------------- target: phases as trajectory_generator.py -------------------------------------------------
struct Target {
    Vec6 q_home = Vec6::Zero(), q_start;
    Eigen::Matrix4d T_start;
    double amp = 0.010, period = 10.0, t_in = 5.0, t_exp = 10.0, t_out = 5.0;
    Vec6 q_ik;  // warm start
    Target() { q_start << 0, 15, -30, 15, 0, 0; T_start = ForwardKinematics(q_start); q_ik = q_start; }
    double Total() const { return t_in + t_exp + t_out; }
    // phase 1 move-in, 2 experiment, 3 move-out; returns joint setpoint [deg] and target z [m]
    int At(double t, Vec6& q, double& z) {
        auto blend = [](double p) { return (1 - std::cos(std::min(1.0, std::max(0.0, p)) * M_PI)) / 2; };
        z = T_start(2, 3);
        if (t <= t_in) { q = q_home + (q_start - q_home) * blend(t / t_in); z = ForwardKinematics(q)(2, 3); return 1; }
        if (t <= t_in + t_exp) {
            Eigen::Matrix4d Tg = T_start;
            z = T_start(2, 3) - amp + amp * std::cos(2 * M_PI * (t - t_in) / period);
            Tg(2, 3) = z;
            q = q_ik = Ik(Tg, q_ik);
            return 2;
        }
        q = q_start + (q_home - q_start) * blend((t - t_in - t_exp) / t_out);
        z = ForwardKinematics(q)(2, 3);
        return 3;
    }
};

// ---------------- simulated arm -----------------------------------------------------------------------------
// Servo model (assumed, to be checked against the real run): the IO thread forwards the newest command every
// 50 ms; each servo then moves toward it as a first-order lag (tau) limited to v_max (speed 10: ~28 deg/s
// measured on our arm), after a dead time. Encoders read every 50 ms.
struct SimArm {
    double tau = 0.10, v_max = 28.0, dead = 0.05, dt = 0.001;
    Vec6 q = Vec6::Zero(), servo_cmd = Vec6::Zero(), pending = Vec6::Zero(), enc = Vec6::Zero();
    std::vector<std::pair<double, Vec6>> delayed;  // (time it reaches the servo, command)
    double t = 0, next_io = 0;
    bool has_pending = false;
    void Send(const Vec6& c) { pending = c; has_pending = true; }
    void Advance(double until) {
        while (t < until - 1e-12) {
            if (t >= next_io) {  // IO thread tick: read encoders, forward the newest command
                enc = q;
                if (has_pending) { delayed.push_back({t + dead, pending}); has_pending = false; }
                next_io += 0.05;
            }
            while (!delayed.empty() && delayed.front().first <= t) { servo_cmd = delayed.front().second; delayed.erase(delayed.begin()); }
            for (int j = 0; j < 6; ++j) {
                const double v = std::max(-v_max, std::min(v_max, (servo_cmd(j) - q(j)) / tau));
                q(j) += v * dt;
            }
            t += dt;
        }
    }
};

int main(int argc, char** argv) {
    bool sim = true; std::string ctrl = "pid", fb = "link", out;
    int runs = 1; double amp = 0.010;
    SimArm proto;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (a == "--sim") sim = true; else if (a == "--arm") sim = false;
        else if (a == "--ctrl") ctrl = next(); else if (a == "--runs") runs = std::stoi(next());
        else if (a == "--amp") amp = std::stod(next()); else if (a == "--feedback") fb = next();
        else if (a == "--out") out = next();
        else if (a == "--tau") proto.tau = std::stod(next()); else if (a == "--dead") proto.dead = std::stod(next());
        else if (a == "--vmax") proto.v_max = std::stod(next());
        else { std::cerr << "unknown argument " << a << "\n"; return 1; }
    }
    if (ctrl != "pid" && ctrl != "secant") { std::cerr << "--ctrl pid|secant\n"; return 1; }
    if (out.empty()) out = "logs/track_" + std::string(sim ? "sim_" : "arm_") + ctrl + ".csv";
    std::signal(SIGINT, on_sigint);

    RobotInterface robot;
    if (!sim) {
        robot.use_gyro_speed = true;
        if (robot.Start(false) != 0) { std::cerr << "Start failed\n"; return 1; }
        const RobotState s0 = robot.GetState();
        for (int j = 0; j < 6; ++j)
            if (std::abs(s0.raw_encoders[j]) > 2.0) { std::cerr << "Arm is not at home (J" << j + 1 << " = " << s0.raw_encoders[j] << "); aborting\n"; robot.Stop(); return 1; }
    }

    std::ofstream log(out);
    log << "run,t,phase,z_target_mm";
    for (const char* g : {"set", "cmd", "meas", "enc", "link", "motor", "u"}) for (int j = 1; j <= 6; ++j) log << "," << g << j;
    log << ",z_enc_mm,z_link_mm,x_enc_mm,x_link_mm\n";
    log << std::fixed << std::setprecision(4);

    const double Ts = 0.1;
    std::vector<controller::min_max> bounds(6, {-1.5, 1.5});
    for (int run = 1; run <= runs && !g_stop; ++run) {
        Target tg; tg.amp = amp;
        pid_controller pid{0.5, 0.0, 0.075, 10.0, 1.0, 0.5, 0.1};
        secant sec;
        controller& c = ctrl == "pid" ? static_cast<controller&>(pid) : static_cast<controller&>(sec);
        SimArm arm = proto;

        auto measure = [&](Vec6& meas, Vec6& enc, Vec6& link, Vec6& motor) {
            if (sim) { enc = arm.enc; link = motor = arm.q; meas = fb == "enc" ? enc : arm.q; return; }
            const RobotState s = robot.GetState();
            for (int j = 0; j < 6; ++j) { enc(j) = s.raw_encoders[j]; link(j) = s.ukf_angles[j]; motor(j) = s.motor_angles[j]; }
            meas = fb == "enc" ? enc : fb == "motor" ? motor : link;
        };
        Vec6 meas, enc, link, motor;
        measure(meas, enc, link, motor);
        std::vector<double> m0(6), sp0(6, 0.0);
        for (int j = 0; j < 6; ++j) m0[j] = meas(j) * kD2R;
        c.init_system(m0, sp0, bounds);
        Vec6 cmd = meas;  // current_cmd_pos_ starts at the measurement (pid.cpp / secant.cpp)

        const auto t0 = std::chrono::steady_clock::now();
        auto next = t0;
        bool aborted = false;
        for (int k = 0; !g_stop; ++k) {
            const double t = k * Ts;
            if (t > tg.Total() + 1.0) break;  // 1 s settle at home
            if (sim) arm.Advance(t); else { next = t0 + std::chrono::microseconds(int64_t(t * 1e6)); std::this_thread::sleep_until(next); }
            Vec6 set; double z;
            const int phase = t > tg.Total() ? 4 : tg.At(t, set, z);
            if (phase == 4) { set.setZero(); z = ForwardKinematics(set)(2, 3); }
            measure(meas, enc, link, motor);
            std::vector<double> m(6), sp(6);
            for (int j = 0; j < 6; ++j) { m[j] = meas(j) * kD2R; sp[j] = set(j) * kD2R; }
            c.update_setpoints(sp);
            c.update_system(m);
            c.compute();
            const std::vector<double> u = c.getOutputs();
            for (int j = 0; j < 6; ++j) cmd(j) = std::max(-180.0, std::min(180.0, cmd(j) + u[j] * Ts * kR2D));  // +-3.14 rad as pid.cpp
            // hardware safety (not part of the controller): stop if a command leaves the tested range
            for (int j = 0; j < 6; ++j)
                if (std::abs(cmd(j)) > 75.0 || std::abs(cmd(j) - set(j)) > 20.0) {
                    std::cerr << "SAFETY STOP: J" << j + 1 << " command " << cmd(j) << " deg, setpoint " << set(j) << " deg\n";
                    aborted = true;
                }
            if (aborted) break;
            if (sim) arm.Send(cmd);
            else { mycobot::Angles a; for (int j = 0; j < 6; ++j) a[j] = cmd(j); robot.SendAngleCommand(a, 10); }

            const Eigen::Vector3d pe = ForwardKinematics(enc).block<3, 1>(0, 3), pl = ForwardKinematics(link).block<3, 1>(0, 3);
            log << run << "," << t << "," << phase << "," << z * 1000;
            for (const Vec6* v : {&set, &cmd, &meas, &enc, &link, &motor}) for (int j = 0; j < 6; ++j) log << "," << (*v)(j);
            for (int j = 0; j < 6; ++j) log << "," << u[j];
            log << "," << pe.z() * 1000 << "," << pl.z() * 1000 << "," << pe.x() * 1000 << "," << pl.x() * 1000 << "\n";
        }
        std::cout << (sim ? "sim " : "arm ") << ctrl << " run " << run << (aborted ? " ABORTED" : " done") << std::endl;
        if (!sim) {  // back home before the next run (speed 10)
            mycobot::Angles home{0, 0, 0, 0, 0, 0};
            robot.SendAngleCommand(home, 10);
            const auto th = std::chrono::steady_clock::now();
            while (std::chrono::steady_clock::now() - th < std::chrono::seconds(15)) {
                const RobotState s = robot.GetState();
                double e = 0; for (int j = 0; j < 6; ++j) e = std::max(e, std::abs(s.raw_encoders[j]));
                if (e < 1.0) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
        if (aborted) break;
    }
    if (!sim) robot.Stop();
    std::cout << "log: " << out << std::endl;
    return 0;
}
