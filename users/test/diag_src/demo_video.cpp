// demo_video.cpp : plays a recorded ee_teleop run for the video: the PICK, then the operator drives, then the PLACE.
// No IK: it replays the joint commands that were sent in the recording (cmd1..6, 10 per second) and the claw keys
// (g = close, r = open); an h in the recording calls RobotInterface::Home(10).
// Segments found from the homing (h) times in the log:
//   PICK  = from the h before the first claw close (g) to the h after it (arm home holding the block)
//   PLACE = from that h to the h after the next claw open (r)
// Keys: q = play the pick, hold w / s = drive the base forward / back (10 %), e = play the place,
//       space = brake / stop a playback (the arm holds), x = quit.
// Usage: demo_video [LOG=logs/ee_teleop_arm_261214_072259.csv] [--drive-pwm 10] [--grip-closed 20]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include "RobotInterface.hpp"

static volatile std::sig_atomic_t g_stop = 0;
struct Row { double t; char key; double cmd[6]; double q[6]; };
struct RawTerminal {
    termios old{}; bool on = false;
    void Enable() { if (!isatty(0)) return; tcgetattr(0, &old); termios t = old; t.c_lflag &= ~(ICANON | ECHO); t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0; tcsetattr(0, TCSANOW, &t); on = true; }
    ~RawTerminal() { if (on) tcsetattr(0, TCSANOW, &old); }
};

int main(int argc, char** argv) {
    std::string log_path = "/home/jetson/NLC_Lab_Arm/users/test/logs/ee_teleop_arm_261214_072259.csv";
    int drive_pwm = 10, grip_closed = 20;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--drive-pwm") drive_pwm = std::stoi(argv[++i]);
        else if (a == "--grip-closed") grip_closed = std::stoi(argv[++i]);
        else log_path = a;
    }
    // ---- read the recording ----
    std::ifstream f(log_path);
    if (!f) { std::fprintf(stderr, "cannot open %s\n", log_path.c_str()); return 1; }
    std::string line; std::getline(f, line);
    std::map<std::string, int> col; { std::stringstream ss(line); std::string c; int i = 0; while (std::getline(ss, c, ',')) col[c] = i++; }
    std::vector<Row> rows;
    while (std::getline(f, line)) {
        std::vector<std::string> v; std::stringstream ss(line); std::string c;
        while (std::getline(ss, c, ',')) v.push_back(c);
        if (v.size() < col.size()) continue;
        Row r; r.t = std::stod(v[col["t"]]); r.key = v[col["key"]].empty() ? '-' : v[col["key"]][0];
        for (int j = 0; j < 6; ++j) { r.cmd[j] = std::stod(v[col["cmd" + std::to_string(j + 1)]]); r.q[j] = std::stod(v[col["q" + std::to_string(j + 1)]]); }
        rows.push_back(r);
    }
    // ---- segments from the homing times ----
    auto find = [&](size_t from, char k) { for (size_t i = from; i < rows.size(); ++i) if (rows[i].key == k) return i; return rows.size(); };
    const size_t g1 = find(0, 'g');
    if (g1 == rows.size()) { std::fprintf(stderr, "no claw close (g) in the recording\n"); return 1; }
    size_t pick_a = 0;
    for (size_t i = g1; i-- > 0;) if (rows[i].key == 'h') { pick_a = i; break; }
    const size_t pick_b = find(g1, 'h');           // h after the close: carried home
    const size_t r1 = find(pick_b, 'r');
    const size_t place_b = find(r1, 'h');          // h after the open
    if (pick_b == rows.size() || place_b == rows.size()) { std::fprintf(stderr, "could not find pick / place homing in the recording\n"); return 1; }
    std::printf("recording %s\n  PICK  %.1f .. %.1f s\n  PLACE %.1f .. %.1f s\n", log_path.c_str(), rows[pick_a].t, rows[pick_b].t,
                rows[pick_b].t, rows[place_b].t);

    // ---- robot ----
    std::signal(SIGINT, [](int) { g_stop = 1; });
    RobotInterface robot;
    RobotInterface::StartOptions o; o.calibrate_imus = false;
    if (robot.Start(o) != 0) { std::fprintf(stderr, "Start failed\n"); return 1; }
    if (!robot.Home(10)) { std::fprintf(stderr, "Home not reached\n"); robot.Stop(); return 1; }
    const bool base_ok = robot.BaseConnected();
    RawTerminal term; term.Enable();
    auto key_now = []() { char ch, k = 0; while (::read(0, &ch, 1) == 1) k = ch; return k; };

    // plays rows [a, b) at 10 per second; returns false if stopped with space / x
    auto play = [&](size_t a, size_t b, const char* name) {
        std::printf("\n%s: playing %.0f s of the recording (space = stop)\n", name, rows[b].t - rows[a].t); std::fflush(stdout);
        if (base_ok) robot.BaseBrake();
        double last[6]; for (int j = 0; j < 6; ++j) last[j] = 1e9;
        auto next = std::chrono::steady_clock::now();
        for (size_t i = a; i < b && !g_stop; ++i) {
            const char k = key_now();
            if (k == 'x') { g_stop = 1; break; }
            if (k == ' ') { std::printf("  stopped\n"); return false; }
            const Row& r = rows[i];
            if (r.key == 'h') {
                robot.Home(10);
                // skip the recorded rows while the original arm was still homing
                while (i + 1 < b) { const Row& n = rows[i + 1]; double m = 0; for (int j = 0; j < 6; ++j) m = std::max(m, std::abs(n.q[j])); if (m < 2.5) break; ++i; }
                for (int j = 0; j < 6; ++j) last[j] = 0;
                next = std::chrono::steady_clock::now();
                continue;
            }
            if (r.key == 'g') robot.SetGripper(grip_closed);
            if (r.key == 'r') robot.SetGripper(100);
            double d = 0; for (int j = 0; j < 6; ++j) d = std::max(d, std::abs(r.cmd[j] - last[j]));
            if (d > 0.3) {
                mycobot::Angles ang; for (int j = 0; j < 6; ++j) { ang[j] = r.cmd[j]; last[j] = r.cmd[j]; }
                robot.SendAngleCommand(ang, 10);
            }
            next += std::chrono::milliseconds(100);
            std::this_thread::sleep_until(next);
        }
        std::printf("  %s done\n", name); std::fflush(stdout);
        return true;
    };

    std::printf("\nREADY: q = pick, hold w / s = drive, e = place, space = brake, x = quit\n"); std::fflush(stdout);
    double drive_until = -1; int dir = 0;
    const auto t0 = std::chrono::steady_clock::now();
    auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    double last_print = 0;
    while (!g_stop) {
        const char k = key_now();
        if (k == 'x') break;
        if (k == 'q') { drive_until = -1; play(pick_a, pick_b + 1, "PICK"); std::printf("READY: hold w / s = drive, e = place\n"); }
        else if (k == 'e') { drive_until = -1; play(pick_b, place_b + 1, "PLACE"); std::printf("READY: q = pick, w / s = drive, e = place, x = quit\n"); }
        else if (k == 'w' || k == 's') { drive_until = now() + 0.6; dir = k == 'w' ? 1 : -1; }  // key repeat has gaps
        else if (k == ' ') drive_until = -1;
        if (base_ok) {
            if (now() < drive_until) robot.SendBaseCommand(dir > 0 ? base::FORWARD : base::REVERSE, drive_pwm);
            else robot.BaseBrake();
        }
        if (now() - last_print > 0.5) {
            const RobotState s = robot.GetState();
            std::printf("\r  base %+7.1f mm  %s   ", s.base_pos.x() * 1000, now() < drive_until ? (dir > 0 ? "DRIVING FORWARD" : "DRIVING BACK   ") : "still          ");
            std::fflush(stdout); last_print = now();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (base_ok) robot.BaseBrake();
    std::printf("\nquitting: arm holds, base brakes\n");
    robot.Stop();
    return 0;
}
