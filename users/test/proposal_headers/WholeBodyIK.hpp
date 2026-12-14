// WholeBodyIK.hpp : inverse kinematics for the arm on the mobile base, 9 DOF (6 joints + base x, y, heading),
// damped least squares with a numeric Jacobian, plus soft collision avoidance.
// Needs GetTransform / LINKS / ForwardKinematics from RobotInterface.hpp (DH model; deg -> metres, arm base frame).
//
// Target: end-effector pose in the WORLD frame (position + orientation).
// Variables z = [q1..q6 (rad) | base dx, dy (m, world) | base dpsi (rad)]. Damping sets the order the solver
// reaches for them: joints (cheap), then base forward/back + turning, then base sideways (expensive: a skid-steer
// cart can't slide sideways, the base controller has to turn, drive and turn back).
// Residual = 6 pose rows + one row per collision check (zero unless closer than the margin):
//   robot spheres (along the links) vs obstacles (sphere / box / horizontal plane, in the world or base frame),
//   and robot spheres vs each other for links >= 3 joints apart (self-collision).
// The solver trades a little pose error for clearance; if nothing is within tolerance, the closest pose found is
// returned with ok = false (feasible fallback).
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace wbik {
using Vec6 = Eigen::Matrix<double, 6, 1>;

struct BasePose { double x = 0, y = 0, psi = 0; };  // world [m, m, rad]
struct Limits { Vec6 lo, hi; };                    // joint limits [deg]
inline Limits DefaultLimits() {
    Limits l;
    l.hi << 165, 165, 165, 165, 165, 175;  // the myCobot 280's full range (2026-12-14: user keeps it out of itself)
    l.lo = -l.hi;
    return l;
}

// ---------------- obstacles ----------------
struct Obstacle {
    enum Kind { Sphere, Box, Below } kind = Sphere;  // Below: everything under z = height is solid (floor / deck)
    bool in_base_frame = true;                        // true: moves with the cart (arm base frame); false: world
    Eigen::Vector3d center = Eigen::Vector3d::Zero(); // Sphere / Box centre
    Eigen::Vector3d half = Eigen::Vector3d::Zero();   // Box half sizes (axis-aligned in its frame)
    double radius = 0, height = 0;                    // Sphere radius / Below height
    int min_link = 2;                                 // only robot spheres on this link and above are checked
    static Obstacle MakeSphere(Eigen::Vector3d c, double r, bool base = false) { Obstacle o; o.kind = Sphere; o.center = c; o.radius = r; o.in_base_frame = base; return o; }
    static Obstacle MakeBox(Eigen::Vector3d c, Eigen::Vector3d h, bool base = true) { Obstacle o; o.kind = Box; o.center = c; o.half = h; o.in_base_frame = base; return o; }
    static Obstacle MakeBelow(double z, bool base = true) { Obstacle o; o.kind = Below; o.height = z; o.in_base_frame = base; return o; }
    // signed distance from point p (same frame) to the obstacle surface
    double Distance(const Eigen::Vector3d& p) const {
        if (kind == Sphere) return (p - center).norm() - radius;
        if (kind == Below) return p.z() - height;
        const Eigen::Vector3d d = (p - center).cwiseAbs() - half;
        return d.cwiseMax(0.0).norm() + std::min(d.maxCoeff(), 0.0);
    }
};

struct Options {
    double pos_tol = 0.003, rot_tol_deg = 1.5;  // "reached"
    double rot_weight = 0.15;                    // [m per rad]: 1 deg of orientation error weighs like 2.6 mm
    bool allow_base = true;
    bool base_forward_only = true;  // base moves only forward / back along its heading (2026-12-14: 15 % PWM
                                    // could not turn the skid-steer cart in place; turning = later)
    double max_base_move = 0.6, max_base_turn = M_PI;  // largest base move one solve may ask for
    // posture (9-DOF solves only): keep the tool between reach_lo and reach_hi m in front of the arm base (along the
    // heading); outside that band the base is pulled along, so it follows the setpoint smoothly instead of waiting
    // for the arm to run out of reach. Inside the band: no pull (the base stays put).
    double reach_lo = -0.05, reach_hi = 0.22, posture_weight = 0.3;
    double min_base_move = 0.02, min_base_turn = 3 * M_PI / 180;  // smaller base moves are not worth driving
    double damp_joint = 1e-4, damp_base_fwd = 3e-2, damp_base_turn = 3e-2, damp_base_side = 3e-1;
    // collision
    double sphere_radius = 0.03;   // robot link spheres [m]
    double margin = 0.02;          // start pushing when closer than this [m]
    double col_weight = 3.0;       // priority of clearance over pose error
    bool self_collision = false;   // off by default (user's call); ee_teleop --self-collision turns it on
    std::vector<Obstacle> obstacles = {Obstacle::MakeBelow(0.02, true)};  // deck under the arm base (2 cm up)
    int iters = 80;
};
struct Result {
    Vec6 q = Vec6::Zero();               // joint angles [deg]
    double base_dx = 0, base_dy = 0, base_dpsi = 0;  // base motion needed, world frame [m, m, rad]
    double pos_err = 0, rot_err_deg = 0;
    double clearance = 1.0;              // smallest distance between robot spheres and obstacles / each other [m]
    bool used_base = false, ok = false;
    bool reachable_with_base = false;  // arm-only result, but a small base move (< min_base_move) would reach it
};

inline Eigen::Isometry3d BaseT(const BasePose& b) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(b.x, b.y, 0.0);
    T.linear() = Eigen::AngleAxisd(b.psi, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return T;
}
inline Eigen::Isometry3d ArmT(const Vec6& q_deg) { Eigen::Isometry3d T; T.matrix() = ForwardKinematics(q_deg); return T; }

// Robot collision spheres in the arm base frame: each joint frame origin, and the middles of the two long links.
struct RobotSphere { Eigen::Vector3d p; int link; };
inline std::vector<RobotSphere> RobotSpheres(const Vec6& q_deg) {
    std::vector<RobotSphere> s;
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    Eigen::Vector3d prev = Eigen::Vector3d::Zero();
    for (int i = 0; i < 6; ++i) {
        T = T * GetTransform(q_deg(i), LINKS[i]);
        const Eigen::Vector3d o = T.block<3, 1>(0, 3);
        if (i == 2 || i == 3) s.push_back({0.5 * (prev + o), i});  // middles of the upper arm / forearm
        s.push_back({o, i + 1});
        prev = o;
    }
    return s;
}

struct Eval { Eigen::VectorXd r; double pos_err, rot_err, clearance; };
inline Eval Residual(const Eigen::VectorXd& z, int n, const BasePose& base, const Eigen::Isometry3d& goal, const Options& o) {
    Vec6 q; for (int j = 0; j < 6; ++j) q(j) = z(j) * 180.0 / M_PI;
    BasePose b = base;
    if (n == 9) { b.x += z(6); b.y += z(7); b.psi += z(8); }
    const Eigen::Isometry3d Tb = BaseT(b), T = Tb * ArmT(q);
    const auto sph = RobotSpheres(q);
    const size_t n_obs = o.obstacles.size() * sph.size();
    std::vector<std::pair<int, int>> pairs;
    if (o.self_collision)
        for (size_t i = 0; i < sph.size(); ++i) for (size_t j = i + 1; j < sph.size(); ++j)
            if (std::abs(sph[i].link - sph[j].link) >= 3) pairs.push_back({int(i), int(j)});
    Eval e;
    const bool posture = n == 9 && o.posture_weight > 0;
    e.r = Eigen::VectorXd::Zero(6 + n_obs + pairs.size() + (posture ? 1 : 0));
    e.r.head<3>() = goal.translation() - T.translation();
    const Eigen::AngleAxisd aa(goal.linear() * T.linear().transpose());
    e.r.segment<3>(3) = aa.axis() * aa.angle() * o.rot_weight;
    e.pos_err = e.r.head<3>().norm(); e.rot_err = std::abs(aa.angle());
    e.clearance = 1.0;
    size_t k = 6;
    auto push = [&](double dist) {  // residual pushes dist up to the margin
        e.clearance = std::min(e.clearance, dist);
        e.r(k++) = dist < o.margin ? o.col_weight * (dist - o.margin) : 0.0;
    };
    for (const auto& ob : o.obstacles)
        for (const auto& s : sph) {
            if (s.link < ob.min_link) { e.r(k++) = 0; continue; }
            const Eigen::Vector3d p = ob.in_base_frame ? s.p : Eigen::Vector3d(Tb * s.p);
            push(ob.Distance(p) - o.sphere_radius);
        }
    for (const auto& pr : pairs) push((sph[pr.first].p - sph[pr.second].p).norm() - 2 * o.sphere_radius);
    if (posture) {  // forward reach of the tool from the (moved) base, along the base heading
        const Eigen::Vector3d rel = T.translation() - Tb.translation();
        const double reach = rel.x() * std::cos(b.psi) + rel.y() * std::sin(b.psi);
        const double out = reach > o.reach_hi ? o.reach_hi - reach : reach < o.reach_lo ? o.reach_lo - reach : 0.0;
        e.r(k++) = o.posture_weight * out;
    }
    return e;
}

inline Result SolveN(const Eigen::Isometry3d& goal, const BasePose& base, const Vec6& seed_deg, const Limits& L,
                     const Options& o, int n) {
    Eigen::VectorXd z = Eigen::VectorXd::Zero(n);
    for (int j = 0; j < 6; ++j) z(j) = seed_deg(j) * M_PI / 180.0;
    Eigen::VectorXd damp(n);
    damp.head(6).setConstant(o.damp_joint);
    if (n == 9) {
        // forward/back along the current heading is cheaper than sideways: damping in the cart's own frame
        const double c = std::cos(base.psi), s = std::sin(base.psi);
        damp(6) = c * c * o.damp_base_fwd + s * s * o.damp_base_side;
        damp(7) = s * s * o.damp_base_fwd + c * c * o.damp_base_side;
        damp(8) = o.damp_base_turn;
    }
    for (int it = 0; it < o.iters; ++it) {
        const Eval e = Residual(z, n, base, goal, o);
        if (e.r.norm() < 1e-6) break;
        Eigen::MatrixXd J(e.r.size(), n);
        for (int i = 0; i < n; ++i) {
            Eigen::VectorXd dz = z; dz(i) += 1e-6;
            J.col(i) = (e.r - Residual(dz, n, base, goal, o).r) / 1e-6;
        }
        Eigen::MatrixXd A = J.transpose() * J;
        A.diagonal() += damp;
        Eigen::VectorXd step = A.ldlt().solve(J.transpose() * e.r);
        const double m = step.head(6).cwiseAbs().maxCoeff();
        if (m > 0.17) step *= 0.17 / m;  // at most ~10 deg per iteration
        z += step;
        for (int j = 0; j < 6; ++j) z(j) = std::clamp(z(j), L.lo(j) * M_PI / 180.0, L.hi(j) * M_PI / 180.0);
        if (n == 9) {
            const double d = std::hypot(z(6), z(7));
            if (d > o.max_base_move) { z(6) *= o.max_base_move / d; z(7) *= o.max_base_move / d; }
            z(8) = std::clamp(z(8), -o.max_base_turn, o.max_base_turn);
            if (o.base_forward_only) {  // keep only the component along the heading, no turn
                const double c = std::cos(base.psi), s = std::sin(base.psi), along = z(6) * c + z(7) * s;
                z(6) = along * c; z(7) = along * s; z(8) = 0.0;
            }
        }
    }
    Result r;
    for (int j = 0; j < 6; ++j) r.q(j) = z(j) * 180.0 / M_PI;
    if (n == 9) { r.base_dx = z(6); r.base_dy = z(7); r.base_dpsi = z(8); }
    const Eval e = Residual(z, n, base, goal, o);
    r.pos_err = e.pos_err; r.rot_err_deg = e.rot_err * 180.0 / M_PI; r.clearance = e.clearance;
    r.ok = r.pos_err < o.pos_tol && r.rot_err_deg < o.rot_tol_deg && r.clearance > 0.0;
    return r;
}

// Base always in the IK: where should the base be (9 DOF incl. the posture preference)? Use SolveN(..., 9) for the
// base target and SolveN(..., 6) at the current base pose for the joint commands (see ee_teleop).
// Solve(): arm alone first; if it can't reach, all 9 DOF (used only if that reaches the target).
inline Result Solve(const Eigen::Isometry3d& goal, const BasePose& base, const Vec6& seed_deg, const Limits& L = DefaultLimits(),
                    const Options& o = Options()) {
    Result a = SolveN(goal, base, seed_deg, L, o, 6);
    if (a.ok || !o.allow_base) return a;
    Result b = SolveN(goal, base, a.q, L, o, 9);
    // The base moves only when that makes the target fully reachable and the move is worth it (>= 2 cm or 3 deg).
    // Otherwise the arm alone goes as close as it can: no hunting with the cart for a target nothing can reach.
    b.used_base = std::hypot(b.base_dx, b.base_dy) > o.min_base_move || std::abs(b.base_dpsi) > o.min_base_turn;
    if (b.ok && b.used_base) return b;
    a.reachable_with_base = b.ok;
    return a;
}
}  // namespace wbik
