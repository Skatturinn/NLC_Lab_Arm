// ee_teleop.cpp : keyboard teleoperation of the end effector (arm + mobile base).
//
//   robot.Start()  (arm + IMUs + base; no IMU calibration sweep: the ESP32 keeps its calibration)
//   robot.Home(10) (all joints to 0 at speed 10, tares the IMUs)
//   setpoint = end-effector pose in the world (position + quaternion), starting at the home pose
// Keys (one press = one step; hold for repeats):
//   w / s  forward / back    a / d  left / right    e / q  up / down          (world frame; step --step-mm)
//   j / l  yaw left / right (about world up)
//   i / k  pitch down / up: tilts the tool axis in its own vertical plane, whatever way it faces
//   u / o  roll left / right (spin about the tool axis)                       (step --step-deg)
//   f      aim the tool straight down (keeps its heading)       SHIFT + key = 5x step (25 mm, 15 deg)
//   g / r  gripper close (grab) / open (release)                 (--grip-closed 20, open = 100)
//   space  stop: setpoint = where the end effector is now, base brakes
//   h      ARM HOME: joints to 0 at speed 10 (base not moved, claw left as it is: carry a cube up);
//          keys wait until it's there, space cancels
//   x      quit (arm holds, base brakes, then asks whether to go home)
// Every 0.1 s: whole-body IK (WholeBodyIK.hpp: arm first, base only if the arm can't reach; closest pose if
// unreachable) -> joint setpoints -> controller (direct | pid | secant from nlc_cpp_lib/controllers.hpp, gains as
// in pid.cpp / secant.cpp) -> SendAngleCommand(command, speed 10). Base: drive / turn in place to the base target.
// SAFETY: arm speed 10; the setpoint may not move more than --leash-mm from the end effector and stays between
// --z-min-mm (default -100 = 5 in below the first 30 mm) and --z-max-mm above the arm base; base 10 % (turns 15 %); space stops everything; Ctrl-C quits like x.
// The IK keeps the arm's link spheres off the deck under the arm (self-collision only with --self-collision);
// joint limits are the arm's full range: keeping the arm out of itself is up to the operator.
// more obstacles: add to ik_opt.obstacles below (Obstacle::MakeSphere / MakeBox / MakeBelow).
// Usage: ee_teleop [--sim] [--ctrl direct|pid|secant] [--no-base] [--keys "wwwqq..."] [--step-mm 5] [--step-deg 3]
//   --sim: no hardware (simulated arm + base). --keys: scripted key presses, one per 0.1 s (for tests).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include "RobotInterface.hpp"
#include "WholeBodyIK.hpp"
#include "nlc_cpp_lib/controllers.hpp"

static volatile std::sig_atomic_t g_stop = 0;
using Vec6 = wbik::Vec6;
static constexpr double D2R = M_PI / 180.0, R2D = 180.0 / M_PI;

struct RawTerminal {  // single key presses without Enter
    termios old{}; bool on = false;
    void Enable() { if (!isatty(0)) return; tcgetattr(0, &old); termios t = old; t.c_lflag &= ~(ICANON | ECHO); t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0; tcsetattr(0, TCSANOW, &t); on = true; }
    ~RawTerminal() { if (on) tcsetattr(0, TCSANOW, &old); }
};

// Simulated hardware for --sim: servos move toward the command at up to 28 deg/s (speed 10), base 0.25 m/s / 30 deg/s
struct SimHW {
    Vec6 q = Vec6::Zero(), cmd = Vec6::Zero();
    wbik::BasePose base; uint8_t flags = base::BRAKE; int speed = 0; double pwm = 0;
    void Step(double dt) {
        for (int j = 0; j < 6; ++j) q(j) += std::clamp(cmd(j) - q(j), -28.0 * dt, 28.0 * dt);
        // like the Pi: PWM ramps at 60 %/s; real cart (2026-12-14 video run): ~0.015 m/s per % above ~2 %, stalls below ~6 %
        const double target = (flags & base::FORWARD) ? speed : (flags & base::REVERSE) ? -speed : 0.0;
        pwm += std::clamp(target - pwm, -60.0 * dt, 60.0 * dt);
        const double v = std::abs(pwm) < 6 ? 0.0 : (pwm > 0 ? 1 : -1) * (std::abs(pwm) - 2) * 0.015;
        base.x += v * dt * std::cos(base.psi); base.y += v * dt * std::sin(base.psi);
        if (flags & base::LEFT) base.psi += 30 * D2R * dt;
        if (flags & base::RIGHT) base.psi -= 30 * D2R * dt;
    }
};

static Eigen::Vector3d Rpy(const Eigen::Quaterniond& q) {  // roll, pitch, yaw [deg] (ZYX)
    const Eigen::Vector3d ypr = q.toRotationMatrix().eulerAngles(2, 1, 0);
    return Eigen::Vector3d(ypr(2), ypr(1), ypr(0)) * R2D;
}

int main(int argc, char** argv) {
    bool sim = false, use_base = true, self_col = false, deck = false; std::string ctrl = "direct", keys;
    // DEMO (--demo PICK_KEYS_FILE DROP_KEYS_FILE), waits at home: q = play the recorded pick (arm only), hold w / s =
    // drive the base forward / back, e = play the recorded drop (relative to where the base is now), space = brake /
    // stop a playback, x = quit. Repeatable.
    std::string demo_pick, demo_drop; int drive_pwm = 10;
    // base follows the arm (macro-mini): comfortable reach band along the heading [m]; outside it the base speed is
    // proportional to how far past the band the setpoint is (--follow-gain), turned into PWM (--pwm-min..--pwm-max)
    double reach_lo = -0.05, reach_hi = 0.18, follow_gain = 3.0, v_max = 0.30, pwm_min = 7, pwm_max = 22, v_per_pwm = 0.015;  // measured in the video run: 7 % 0.07, 8 % 0.08, 10 % 0.12 m/s
    double v_base_min = 0.22;  // ~17 % PWM (user: 15-18 %)  // [m/s] setpoint speed while the base follows (2026-12-14: 0.08 felt slow in the video run, --v-base-min)
    double step_mm = 5, step_deg = 3, leash_mm = 150, z_min_mm = -100, z_max_mm = 380, max_target_step = 8;
    int grip_closed = 20;
    bool gripper_init = true;
    bool base_turn = false;  // --base-turn: let the IK turn / sidestep the base (default: forward / back only)  // --no-gripper-init: restart while holding a cube (the init can move the claw)
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&] { return std::string(argv[++i]); };
        if (a == "--sim") sim = true; else if (a == "--no-base") use_base = false; else if (a == "--ctrl") ctrl = next();
        else if (a == "--demo") { demo_pick = next(); demo_drop = next(); }
        else if (a == "--drive-pwm") drive_pwm = std::stoi(next());
        else if (a == "--keys") keys = next(); else if (a == "--step-mm") step_mm = std::stod(next());
        else if (a == "--step-deg") step_deg = std::stod(next()); else if (a == "--leash-mm") leash_mm = std::stod(next());
        else if (a == "--self-collision") self_col = true;
        else if (a == "--deck") deck = true;
        else if (a == "--grip-closed") grip_closed = std::stoi(next());
        else if (a == "--no-gripper-init") gripper_init = false;
        else if (a == "--base-turn") base_turn = true;
        else if (a == "--follow-gain") follow_gain = std::stod(next());
        else if (a == "--pwm-min") pwm_min = std::stod(next()); else if (a == "--pwm-max") pwm_max = std::stod(next());
        else if (a == "--reach-hi-mm") reach_hi = std::stod(next()) / 1000.0;
        else if (a == "--v-base-min") v_base_min = std::stod(next());
        else if (a == "--z-max-mm") z_max_mm = std::stod(next()); else if (a == "--z-min-mm") z_min_mm = std::stod(next());
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 1; }
    }
    if (ctrl != "direct" && ctrl != "pid" && ctrl != "secant") { std::fprintf(stderr, "--ctrl direct|pid|secant\n"); return 1; }
    std::signal(SIGINT, [](int) { g_stop = 1; });
    const bool demo = !demo_pick.empty();
    std::string pick_script, drop_script;
    if (demo) {
        auto slurp = [](const std::string& f) { std::ifstream in(f); return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); };
        pick_script = slurp(demo_pick); drop_script = slurp(demo_drop);
        if (pick_script.empty() || drop_script.empty()) { std::fprintf(stderr, "demo: cannot read %s / %s\n", demo_pick.c_str(), demo_drop.c_str()); return 1; }
    }
    int phase = demo ? 2 : 0;  // 0 normal teleop | 1 PICK (recorded) | 2 DRIVE / wait (operator) | 3 DROP (recorded)
    double drive_until = -1; int drive_key_dir = 0;

    RobotInterface robot;
    SimHW hw;
    if (!sim) {
        RobotInterface::StartOptions o;
        o.calibrate_imus = false; o.base = use_base; o.init_gripper = gripper_init;
        if (robot.Start(o) != 0) { std::fprintf(stderr, "Start failed\n"); return 1; }
        if (!robot.Home(10)) {  // teleop starts only from home: never from an unknown pose
            std::fprintf(stderr, "Home not reached: is the arm powered? Not starting teleop.\n");
            robot.Stop();
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    const bool base_ok = use_base && (sim || robot.BaseConnected());

    // current state: joint angles (link, deg), base pose, end effector in the world
    auto read_state = [&](Vec6& q, wbik::BasePose& b) {
        if (sim) { q = hw.q; b = hw.base; return; }
        const RobotState s = robot.GetState();
        for (int j = 0; j < 6; ++j) q(j) = s.ukf_angles[j];
        b = {s.base_pos.x(), s.base_pos.y(), s.base_heading_deg * D2R};
    };
    auto ee_world = [&](const Vec6& q, const wbik::BasePose& b) { return wbik::BaseT(b) * wbik::ArmT(q); };

    Vec6 q, q_ik; wbik::BasePose bp;
    read_state(q, bp);
    q_ik = q;
    const Eigen::Isometry3d home = ee_world(q, bp);
    Eigen::Vector3d sp_pos = home.translation();
    Eigen::Quaterniond sp_rot(home.linear());

    // controllers (radians, as in pid.cpp / secant.cpp): output = joint velocity [rad/s], integrated to a command
    pid_controller pid{0.5, 0.0, 0.075, 10.0, 1.0, 0.5, 0.1};
    secant sec;
    controller* c = ctrl == "pid" ? static_cast<controller*>(&pid) : ctrl == "secant" ? static_cast<controller*>(&sec) : nullptr;
    std::vector<controller::min_max> bounds(6, {-1.5, 1.5});
    if (c) { std::vector<double> m(6), sp(6); for (int j = 0; j < 6; ++j) m[j] = sp[j] = q(j) * D2R; c->init_system(m, sp, bounds); }
    Vec6 cmd = q, last_sent = q;
    if (sim) hw.cmd = q;

    // base target (world), set when the IK needs the base
    bool base_moving = false; wbik::BasePose base_goal; int base_phase = 0;
    bool arm_homing = false;  // 'h': joint-space move to all zeros, IK paused
    std::vector<Vec6> home_hist;
    double reach_excess = 0, v_base_cmd = 0;  // setpoint past the reach band [m] (+ front, - back), base speed asked
    bool base_driving = false; int base_pwm = 0, drive_sign = 0;
    wbik::Options ik_opt;
    ik_opt.self_collision = self_col;
    ik_opt.base_forward_only = !base_turn;
    // deck under the arm: 5 cm below the lowest setpoint (link sphere 3 cm + margin 2 cm), so the tool can reach it
    // no deck obstacle by default (2026-12-14: an endless plane under the arm also blocked reaching down beside the
    // cart for the cube; keeping clear of the cart is up to the operator). --deck adds it back (plane under the base).
    ik_opt.obstacles.clear();
    if (deck) ik_opt.obstacles = {wbik::Obstacle::MakeBelow(z_min_mm / 1000.0 - 0.05, true)};  // obstacles: ik_opt.obstacles.push_back(wbik::Obstacle::MakeBox(centre, half_sizes, /*base frame*/ true));
    uint8_t base_flags = base::BRAKE;
    auto base_cmd = [&](uint8_t f, int spd) { base_flags = f; base_pwm = spd; if (sim) { hw.flags = f; hw.speed = spd; } else robot.SendBaseCommand(f, spd); };

    // every run its own log (2026-12-14: a real-arm session was overwritten by later simulation runs)
    char stamp[32]; { const std::time_t tt = std::time(nullptr); std::strftime(stamp, sizeof stamp, "%y%m%d_%H%M%S", std::localtime(&tt)); }
    const std::string log_path = std::string("/home/jetson/NLC_Lab_Arm/users/test/logs/ee_teleop_") + (sim ? "sim_" : "arm_") + stamp + ".csv";
    std::ofstream log(log_path);
    log << "t,key,sp_x,sp_y,sp_z,sp_qw,sp_qx,sp_qy,sp_qz,ee_x,ee_y,ee_z,ee_qw,ee_qx,ee_qy,ee_qz,ik_ok,ik_pos_err_mm,ik_rot_err_deg,"
           "clearance_mm,base_dx,base_dy,base_dpsi_deg,qik1,qik2,qik3,qik4,qik5,qik6,q1,q2,q3,q4,q5,q6,cmd1,cmd2,cmd3,cmd4,cmd5,cmd6,base_x,base_y,base_psi_deg,base_flags,base_pwm,v_base_cmd,reach_excess\n";
    log << std::fixed << std::setprecision(5);

    RawTerminal term;
    if (keys.empty() || demo) term.Enable();
    std::printf("\033[2J");
    const auto t0 = std::chrono::steady_clock::now();
    auto next = t0;
    size_t key_i = 0; int frame = 0; std::string msg = "ready";
    const double Ts = 0.1;
    while (!g_stop) {
        next += std::chrono::milliseconds(100);
        if (sim && !keys.empty()) { for (int k = 0; k < 10; ++k) hw.Step(0.01); }  // scripted sim runs faster than real time
        else std::this_thread::sleep_until(next);
        if (sim && keys.empty()) for (int k = 0; k < 10; ++k) hw.Step(0.01);
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        read_state(q, bp);
        const Eigen::Isometry3d ee = ee_world(q, bp);

        // ---- keys -> setpoint ----
        char key = 0;
        if (phase == 1 || phase == 3) {  // DEMO, recorded part: the script, but space / x from the keyboard still stop
            char ch, live = 0; while (::read(0, &ch, 1) == 1) live = ch;
            const std::string& sc = phase == 1 ? pick_script : drop_script;
            if (live == 'x') { g_stop = 1; msg = "demo stopped by the operator"; }
            else if (live == ' ') { phase = 2; key = ' '; msg = "playback stopped (space): q = pick, w/s = drive, e = drop"; }
            else if (arm_homing) {}  // the script waits while the arm homes (as the operator did in the recording)
            else if (key_i < sc.size()) key = sc[key_i++];
            else if (!arm_homing) {  // script finished and the arm is home
                msg = phase == 1 ? "PICKED: hold w / s to drive, e = drop, q = pick again" : "DROPPED: q = pick, w / s = drive, e = drop again";
                phase = 2;
            }
        } else if (phase == 2) {  // DEMO, operator drives the base; the arm holds its joints
            char ch; while (::read(0, &ch, 1) == 1) key = ch;
            if (key == 'w' || key == 's') { drive_until = t + 0.6; drive_key_dir = key == 'w' ? 1 : -1; }  // key repeat has gaps
            else if (key == ' ') { drive_until = -1; }
            else if (key == 'q') { drive_until = -1; phase = 1; key_i = 0; msg = "PICK: playing the recorded pick"; }
            else if (key == 'e') { drive_until = -1; phase = 3; key_i = 0; msg = "DROP: playing the recorded drop"; }
            else if (key == 'x') g_stop = 1;
            key = 0;
            if (base_ok) {
                if (t < drive_until) base_cmd(drive_key_dir > 0 ? base::FORWARD : base::REVERSE, drive_pwm);
                else if (base_flags != base::BRAKE) base_cmd(base::BRAKE, 0);
            }
        } else if (!keys.empty()) { if (key_i < keys.size()) key = keys[key_i++]; else if (frame > int(keys.size()) + 60) break; }
        else { char ch; while (read(0, &ch, 1) == 1) key = ch; }  // latest key this cycle
        if (arm_homing && key && key != ' ' && key != 'x') key = 0;  // keys wait until the arm is home
        if (arm_homing && key == ' ') { arm_homing = false; }       // space cancels homing (setpoint = here, below)
        if (key) {
            Eigen::Vector3d dp = Eigen::Vector3d::Zero(); Eigen::Quaterniond dq = Eigen::Quaterniond::Identity(); bool local = false;
            const bool big = key >= 'A' && key <= 'Z';
            if (big) key = char(key - 'A' + 'a');
            const double st = step_mm / 1000.0 * (big ? 5 : 1), ang = step_deg * D2R * (big ? 5 : 1);
            // tool axis = z of the last DH frame (points forward at home). "Aim" axis for i/k: horizontal, at right
            // angles to the tool axis, so the tool tilts up / down in its own vertical plane
            const Eigen::Vector3d tool = sp_rot * Eigen::Vector3d::UnitZ();
            Eigen::Vector3d aim_axis = Eigen::Vector3d::UnitZ().cross(tool);
            if (aim_axis.norm() < 1e-3) aim_axis = sp_rot * Eigen::Vector3d::UnitY();  // tool vertical: use its own y
            aim_axis.normalize();
            switch (key) {
                case 'w': dp.x() = st; break;  case 's': dp.x() = -st; break;
                case 'a': dp.y() = st; break;  case 'd': dp.y() = -st; break;
                case 'e': dp.z() = st; break;  case 'q': dp.z() = -st; break;
                case 'j': dq = Eigen::AngleAxisd(ang, Eigen::Vector3d::UnitZ()); break;
                case 'l': dq = Eigen::AngleAxisd(-ang, Eigen::Vector3d::UnitZ()); break;
                case 'i': dq = Eigen::AngleAxisd(ang, aim_axis); break;    // pitch DOWN (claw towards the floor)
                case 'k': dq = Eigen::AngleAxisd(-ang, aim_axis); break;   // pitch up
                case 'g': if (!sim) robot.SetGripper(grip_closed); msg = "gripper CLOSE"; break;
                case 'r': if (!sim) robot.SetGripper(100); msg = "gripper OPEN"; break;
                case 'f': dq = Eigen::Quaterniond::FromTwoVectors(tool, -Eigen::Vector3d::UnitZ()); msg = "aim down"; break;
                case 'u': dq = Eigen::AngleAxisd(ang, Eigen::Vector3d::UnitZ()); local = true; break;
                case 'o': dq = Eigen::AngleAxisd(-ang, Eigen::Vector3d::UnitZ()); local = true; break;
                case ' ':
                    sp_pos = ee.translation(); sp_rot = Eigen::Quaterniond(ee.linear()); base_moving = false; base_driving = false;
                    if (base_ok) base_cmd(base::BRAKE, 0);
                    msg = "STOP: setpoint = end effector";
                    break;
                case 'h':
                    base_moving = false; base_driving = false; if (base_ok) base_cmd(base::BRAKE, 0);
                    if (!sim) {  // RobotInterface::Home (all joints to 0 at speed 10, waits, tares the IMUs); claw untouched
                        msg = "ARM -> HOME (RobotInterface::Home, speed 10)";
                        robot.Home(10);
                        read_state(q, bp);
                        q_ik = q; cmd = q; last_sent = cmd;
                        if (c) { std::vector<double> m(6); for (int j = 0; j < 6; ++j) m[j] = q(j) * D2R; c->init_system(m, m, bounds); }
                        const Eigen::Isometry3d hp = ee_world(q, bp);
                        sp_pos = hp.translation(); sp_rot = Eigen::Quaterniond(hp.linear()).normalized();
                        msg = "arm at home";
                    } else { arm_homing = true; msg = "ARM -> HOME (simulated)"; }
                    break;
                case 'x': g_stop = 1; break;
                default: break;
            }
            // while the base is following, a key pushing the same way moves the setpoint at least as fast as the
            // base's slowest roll (v_base_min), so the base never outruns the setpoint and keeps driving smoothly
            if (base_driving && dp.norm() > 0) {
                const Eigen::Vector3d head(std::cos(bp.psi), std::sin(bp.psi), 0.0);
                const double along = dp.dot(head);
                if (along * drive_sign > 0 && std::abs(along) < v_base_min * 0.1) dp += head * (drive_sign * v_base_min * 0.1 - along);
            }
            Eigen::Vector3d new_pos = sp_pos + dp;
            if (new_pos.z() > z_max_mm / 1000.0 && dp.z() > 0) { new_pos.z() = std::max(sp_pos.z(), z_max_mm / 1000.0); msg = "TOP LIMIT"; }
            if (new_pos.z() < z_min_mm / 1000.0 && dp.z() < 0) { new_pos.z() = std::min(sp_pos.z(), z_min_mm / 1000.0); msg = "BOTTOM LIMIT"; }
            if ((new_pos - ee.translation()).norm() * 1000 > leash_mm && dp.norm() > 0 &&
                (new_pos - ee.translation()).norm() > (sp_pos - ee.translation()).norm()) {
                msg = "LEASH: setpoint is " + std::to_string(int(leash_mm)) + " mm ahead of the arm; wait for it";
            } else {
                sp_pos = new_pos;
                sp_rot = (local ? sp_rot * dq : dq * sp_rot).normalized();
                if (key != ' ' && key != 'h' && key != 'x' && key != 'f' && key != 'g' && key != 'r') msg = std::string("key ") + key + (big ? " (big step)" : "");
            }
        }
        if (g_stop) break;

        // ---- whole-body IK ----
        Eigen::Isometry3d goal = Eigen::Isometry3d::Identity();
        goal.translation() = sp_pos; goal.linear() = sp_rot.toRotationMatrix();
        wbik::Options opt = ik_opt;
        opt.allow_base = base_ok && !base_moving;  // the base target is kept until the base gets there
        wbik::Result ik;
        if (arm_homing) {
            // joint-space home: target all zeros; done when every joint is within 1.5 deg, then the setpoint
            // continues from the home pose (wherever the base is)
            ik.q.setZero(); ik.ok = true;
            // done: every joint within 2.5 deg, or stopped (< 0.2 deg in 1 s) within 5 deg (servo dead-band:
            // 2026-12-14 J4 stopped at -1.6 deg and the old 1.5 deg check never finished)
            home_hist.push_back(q); if (home_hist.size() > 10) home_hist.erase(home_hist.begin());
            const bool stalled = home_hist.size() == 10 && (home_hist.back() - home_hist.front()).cwiseAbs().maxCoeff() < 0.2;
            if (q.cwiseAbs().maxCoeff() < 2.5 || (stalled && q.cwiseAbs().maxCoeff() < 5.0)) {
                home_hist.clear();
                arm_homing = false;
                const Eigen::Isometry3d h = ee_world(Vec6::Zero(), bp);
                sp_pos = h.translation(); sp_rot = Eigen::Quaterniond(h.linear()).normalized();
                msg = "arm at home";
            }
        } else if (phase == 2) {
            // DRIVE: the arm keeps its joints and rides with the base; the setpoint follows the end effector
            ik.q = q_ik; ik.ok = true;
            const Eigen::Isometry3d e2 = ee_world(q_ik, bp);
            sp_pos = e2.translation(); sp_rot = Eigen::Quaterniond(e2.linear()).normalized();
        } else if (phase == 1 || phase == 3) {
            opt.allow_base = false;  // recorded arm motion: no base following
            ik = wbik::Solve(goal, bp, q_ik, wbik::DefaultLimits(), opt);
        } else if (base_ok && !base_turn) {
            // macro-mini: the arm is solved for where the base IS now (the end effector stays on the setpoint while
            // the base moves underneath); the base speed follows how far the setpoint is past the reach band (below)
            const double sp_fwd = (sp_pos.x() - bp.x) * std::cos(bp.psi) + (sp_pos.y() - bp.y) * std::sin(bp.psi);
            reach_excess = sp_fwd > reach_hi ? sp_fwd - reach_hi : sp_fwd < reach_lo ? sp_fwd - reach_lo : 0.0;
            ik = wbik::SolveN(goal, bp, q_ik, wbik::DefaultLimits(), opt, 6);
            ik.reachable_with_base = reach_excess != 0.0 || base_driving;  // the base will bring it in reach
            ik.used_base = false;
        } else {
            ik = wbik::Solve(goal, bp, q_ik, wbik::DefaultLimits(), opt);
        }
        // smooth: the joint target moves at most max_target_step deg per 0.1 s (no lurches when the IK solution
        // jumps, e.g. a wrist flip: 27 jumps of 10-38 deg in the first arm session); the arm still gets there
        {
            Vec6 dqt = ik.q - q_ik;
            const double m = dqt.cwiseAbs().maxCoeff();
            if (m > max_target_step) dqt *= max_target_step / m;
            q_ik += dqt;
        }
        const wbik::BasePose bp_after = ik.used_base
            ? wbik::BasePose{bp.x + ik.base_dx, bp.y + ik.base_dy, bp.psi + ik.base_dpsi} : (base_moving ? base_goal : bp);
        if (ik.used_base) { base_goal = bp_after; base_moving = true; base_phase = 0; }
        // (while the base drives, or when a small base move would reach it, the arm only goes as close as it can)
        if (!ik.ok && !base_moving && !ik.reachable_with_base) {
            // out of reach even with the base: the setpoint goes back to the closest reachable pose, so it stays on
            // the edge of the workspace instead of running away (the arm goes there too)
            const Eigen::Isometry3d reach = ee_world(ik.q, bp_after);
            sp_pos = reach.translation();
            sp_rot = Eigen::Quaterniond(reach.linear()).normalized();
            msg = "OUT OF REACH: setpoint held at the closest reachable pose";
        }

        // ---- base speed, proportional (continuous, no on/off thresholds): v = gain * (distance past the reach
        //      band), at most v_max; PWM = pwm_min + |v| / v_per_pwm (pwm_min: below it the cart does not roll),
        //      capped at pwm_max. Inside the band: brake. The Pi ramps the PWM at 60 %/s, so speed changes are gentle.
        if (base_ok && !base_turn && !arm_homing && phase == 0) {
            v_base_cmd = std::clamp(follow_gain * reach_excess, -v_max, v_max);
            // hysteresis: start once > 1 cm past the band; once driving, keep going (at least the slowest PWM)
            // until the setpoint is 2 cm back inside the band (the cart's slowest roll is faster than a held key)
            const double sp_fwd_now = (sp_pos.x() - bp.x) * std::cos(bp.psi) + (sp_pos.y() - bp.y) * std::sin(bp.psi);
            const bool start = std::abs(reach_excess) > 0.01;
            const bool keep = base_driving && ((drive_sign > 0 && sp_fwd_now > reach_hi - 0.02) || (drive_sign < 0 && sp_fwd_now < reach_lo + 0.02));
            if (start && !base_driving) drive_sign = reach_excess > 0 ? 1 : -1;
            if (!start && !keep) { if (base_driving || base_flags != base::BRAKE) base_cmd(base::BRAKE, 0); base_driving = false; }
            else {
                if (std::abs(v_base_cmd) < 1e-3) v_base_cmd = drive_sign * 1e-3;  // inside the band but still finishing
                // measured line: speed = 0.015 m/s per % above ~2 % -> PWM = 2 + v / 0.015, never below pwm_min (stall)
                const int pwm = int(std::lround(std::clamp(2.0 + std::abs(v_base_cmd) / v_per_pwm, pwm_min, pwm_max)));
                base_cmd(v_base_cmd > 0 ? base::FORWARD : base::REVERSE, pwm);
                base_driving = true;
            }
            base_moving = base_driving;
        }
        // ---- base: go to (x, y, heading) (only with --base-turn). A skid-steer cart can't slide sideways, so:
        //      phase 0: turn to face the goal point (or face away from it, whichever turn is smaller, then reverse)
        //      phase 1: drive to it          phase 2: turn to the goal heading
        if (base_ok && base_turn && base_moving) {
            const double gx = base_goal.x - bp.x, gy = base_goal.y - bp.y, dist = std::hypot(gx, gy);
            const double along = gx * std::cos(bp.psi) + gy * std::sin(bp.psi);
            double travel_heading = std::atan2(gy, gx);
            if (std::abs(std::remainder(travel_heading - bp.psi, 2 * M_PI)) > M_PI / 2) travel_heading += M_PI;  // reverse instead
            if (base_phase == 0 && dist < 0.015) base_phase = 2;
            if (base_phase == 0) {
                const double e = std::remainder(travel_heading - bp.psi, 2 * M_PI);
                if (std::abs(e) > 3 * D2R) base_cmd(e > 0 ? base::LEFT : base::RIGHT, 15); else base_phase = 1;
            }
            if (base_phase == 1) {
                if (std::abs(along) > 0.015) base_cmd(along > 0 ? base::FORWARD : base::REVERSE, 10); else base_phase = 2;
            }
            if (base_phase == 2) {
                const double e = std::remainder(base_goal.psi - bp.psi, 2 * M_PI);
                if (std::abs(e) > 3 * D2R) base_cmd(e > 0 ? base::LEFT : base::RIGHT, 15);
                else { base_cmd(base::BRAKE, 0); base_moving = false; }
            }
        }

        // ---- arm controller -> command (deg) ----
        if (arm_homing) { cmd.setZero(); q_ik.setZero(); }  // straight to the servos (no controller)
        else if (!c) cmd = q_ik;
        else {
            std::vector<double> m(6), sp(6);
            for (int j = 0; j < 6; ++j) { m[j] = q(j) * D2R; sp[j] = q_ik(j) * D2R; }
            c->update_setpoints(sp); c->update_system(m); c->compute();
            const auto u = c->getOutputs();
            for (int j = 0; j < 6; ++j) cmd(j) += u[j] * Ts * R2D;
        }
        const wbik::Limits L = wbik::DefaultLimits();
        for (int j = 0; j < 6; ++j) cmd(j) = std::clamp(cmd(j), L.lo(j), L.hi(j));
        if ((cmd - last_sent).cwiseAbs().maxCoeff() > 0.3) {
            if (sim) hw.cmd = cmd;
            else { mycobot::Angles a; for (int j = 0; j < 6; ++j) a[j] = cmd(j); robot.SendAngleCommand(a, 10); }
            last_sent = cmd;
        }

        // ---- log + screen ----
        const Eigen::Quaterniond eq(ee.linear());
        log << t << "," << (key ? key : '-') << "," << sp_pos.x() << "," << sp_pos.y() << "," << sp_pos.z() << "," << sp_rot.w() << ","
            << sp_rot.x() << "," << sp_rot.y() << "," << sp_rot.z() << "," << ee.translation().x() << "," << ee.translation().y() << ","
            << ee.translation().z() << "," << eq.w() << "," << eq.x() << "," << eq.y() << "," << eq.z() << "," << ik.ok << ","
            << ik.pos_err * 1000 << "," << ik.rot_err_deg << "," << ik.clearance * 1000 << "," << ik.base_dx << "," << ik.base_dy << "," << ik.base_dpsi * R2D;
        for (int j = 0; j < 6; ++j) log << "," << q_ik(j);
        for (int j = 0; j < 6; ++j) log << "," << q(j);
        for (int j = 0; j < 6; ++j) log << "," << cmd(j);
        log << "," << bp.x << "," << bp.y << "," << bp.psi * R2D << "," << int(base_flags) << "," << (base_driving ? base_pwm : 0) << "," << v_base_cmd << "," << reach_excess << "\n";
        if (++frame % 2 == 0 && (keys.empty() || demo)) {
            const Eigen::Vector3d sr = Rpy(sp_rot), er = Rpy(eq);
            std::printf("\033[H");
            std::printf("End-effector teleop (%s, controller %s, base %s)   x quit, space stop, h home, f aim down, g/r grip close/open\033[K\n\033[K\n",
                        sim ? "SIM" : "robot", ctrl.c_str(), base_ok ? "on" : "off");
            std::printf("            x [mm]   y [mm]   z [mm]   roll   pitch    yaw\033[K\n");
            std::printf(" setpoint  %7.1f  %7.1f  %7.1f  %6.1f %6.1f %6.1f\033[K\n", sp_pos.x() * 1000, sp_pos.y() * 1000, sp_pos.z() * 1000, sr.x(), sr.y(), sr.z());
            std::printf(" actual    %7.1f  %7.1f  %7.1f  %6.1f %6.1f %6.1f\033[K\n", ee.translation().x() * 1000, ee.translation().y() * 1000,
                        ee.translation().z() * 1000, er.x(), er.y(), er.z());
            std::printf("\033[K\n IK: %s  (off by %.1f mm, %.1f deg; clearance %.0f mm)%s\033[K\n", ik.ok ? "reachable" : "NOT reachable, going as close as possible",
                        ik.pos_err * 1000, ik.rot_err_deg, ik.clearance * 1000, ik.used_base ? "  -> needs the BASE" : "");
            std::printf(" joints target %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f\033[K\n", q_ik(0), q_ik(1), q_ik(2), q_ik(3), q_ik(4), q_ik(5));
            std::printf(" joints now    %6.1f %6.1f %6.1f %6.1f %6.1f %6.1f\033[K\n", q(0), q(1), q(2), q(3), q(4), q(5));
            std::printf(" base  x %6.1f mm  y %6.1f mm  heading %6.1f deg | following: %s %.0f mm past the reach band -> %.2f m/s (PWM %d %%)\033[K\n",
                        bp.x * 1000, bp.y * 1000, bp.psi * R2D, reach_excess > 0 ? "forward" : reach_excess < 0 ? "back" : "none",
                        std::abs(reach_excess) * 1000, v_base_cmd, base_driving ? base_pwm : 0);
            std::printf("\033[K\n %s\033[K\n", msg.c_str());
            std::fflush(stdout);
        }
    }
    // exit: arm holds where it is, base brakes
    if (base_ok) base_cmd(base::BRAKE, 0);
    if (!sim) {
        read_state(q, bp);
        mycobot::Angles a; for (int j = 0; j < 6; ++j) a[j] = q(j);
        robot.SendAngleCommand(a, 10);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if ((keys.empty() || demo) && isatty(0)) {  // ask whether to go home
            char ch; while (::read(0, &ch, 1) == 1) {}  // drop keys still in the buffer
            std::printf("\nGo home (all joints to 0 at speed 10)? y/n: ");
            std::fflush(stdout);
            char ans = 0;
            while (ans != 'y' && ans != 'n' && ans != 'Y' && ans != 'N') {
                if (::read(0, &ans, 1) != 1) { ans = 0; std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
            }
            std::printf("%c\n", ans);
            if (ans == 'y' || ans == 'Y') robot.Home(10);
        }
        robot.Stop();
    }
    read_state(q, bp);
    const Eigen::Isometry3d ee = ee_world(q, bp);
    std::printf("\nend: setpoint %.1f %.1f %.1f mm, end effector %.1f %.1f %.1f mm, base %.1f %.1f mm %.1f deg | log %s\n",
                sp_pos.x() * 1000, sp_pos.y() * 1000, sp_pos.z() * 1000, ee.translation().x() * 1000, ee.translation().y() * 1000,
                ee.translation().z() * 1000, bp.x * 1000, bp.y * 1000, bp.psi * R2D, log_path.c_str());
    return 0;
}
