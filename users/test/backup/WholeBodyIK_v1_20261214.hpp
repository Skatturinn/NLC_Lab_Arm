// WholeBodyIK.hpp : inverse kinematics for the arm on the mobile base (damped least squares, numeric Jacobian).
// Needs ForwardKinematics() from RobotInterface.hpp (DH model, joint angles in deg -> metres, arm base frame).
//
// Target: end-effector pose in the WORLD frame (position + orientation quaternion).
// Variables: 6 joint angles, and only if the arm alone can't reach, 2 base motions: dx (drive forward/back along
// the current heading) and dpsi (turn in place). A skid-steer cart cannot move sideways, so reaching to the side
// is done by turning. The base is damped much more than the joints, so the solver moves the arm first.
// If no solution is within tolerance, the closest pose found is returned with ok = false (feasible fallback:
// the arm goes as close as it can instead of refusing).
#pragma once
#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace wbik {
using Vec6 = Eigen::Matrix<double, 6, 1>;

struct BasePose { double x = 0, y = 0, psi = 0; };  // world [m, m, rad]
struct Limits { Vec6 lo, hi; };                    // joint limits [deg]
inline Limits DefaultLimits() {
    // inside the myCobot 280's +-165 deg, with margin; J6 +-170
    Limits l;
    l.hi << 160, 130, 140, 140, 160, 170;
    l.lo = -l.hi;
    return l;
}
struct Options {
    double pos_tol = 0.003, rot_tol_deg = 1.5;  // "reached"
    double rot_weight = 0.15;                    // [m per rad]: 1 deg of orientation error weighs like 2.6 mm
    bool allow_base = true;
    double max_base_dx = 0.5, max_base_dpsi = M_PI / 2;  // largest base move one solve may ask for
    int iters = 80;
};
struct Result {
    Vec6 q = Vec6::Zero();           // joint angles [deg]
    double base_dx = 0, base_dpsi = 0;  // base motion needed [m, rad] (0 when the arm reaches alone)
    double pos_err = 0, rot_err_deg = 0;
    bool used_base = false, ok = false;
};

inline Eigen::Isometry3d BaseT(const BasePose& b) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(b.x, b.y, 0.0);
    T.linear() = Eigen::AngleAxisd(b.psi, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return T;
}
inline Eigen::Isometry3d ArmT(const Vec6& q_deg) {
    Eigen::Isometry3d T;
    T.matrix() = ForwardKinematics(q_deg);
    return T;
}
// weighted 6-vector error: position [m], orientation [rad] * rot_weight (rotation vector of R_goal * R^T)
inline Eigen::Matrix<double, 6, 1> PoseErr(const Eigen::Isometry3d& T, const Eigen::Isometry3d& G, double rot_weight,
                                           double* pos_err = nullptr, double* rot_err = nullptr) {
    Eigen::Matrix<double, 6, 1> e;
    e.head<3>() = G.translation() - T.translation();
    const Eigen::AngleAxisd aa(G.linear() * T.linear().transpose());
    e.tail<3>() = aa.axis() * aa.angle() * rot_weight;
    if (pos_err) *pos_err = e.head<3>().norm();
    if (rot_err) *rot_err = std::abs(aa.angle());
    return e;
}

// z = [q1..q6 (rad), dx (m), dpsi (rad)]; n = 6 (arm only) or 8 (with base)
inline Result SolveN(const Eigen::Isometry3d& goal, const BasePose& base, const Vec6& seed_deg, const Limits& L,
                     const Options& o, int n) {
    Eigen::VectorXd z = Eigen::VectorXd::Zero(n);
    for (int j = 0; j < 6; ++j) z(j) = seed_deg(j) * M_PI / 180.0;
    auto pose = [&](const Eigen::VectorXd& v) {
        Vec6 q; for (int j = 0; j < 6; ++j) q(j) = v(j) * 180.0 / M_PI;
        BasePose b = base;
        if (n == 8) { b.x += v(6) * std::cos(base.psi); b.y += v(6) * std::sin(base.psi); b.psi += v(7); }
        return BaseT(b) * ArmT(q);
    };
    Eigen::VectorXd damp(n);
    damp.head(6).setConstant(1e-4);
    if (n == 8) { damp(6) = 3e-2; damp(7) = 3e-2; }  // base moves only when the arm can't
    for (int it = 0; it < o.iters; ++it) {
        const Eigen::Isometry3d T = pose(z);
        const auto e = PoseErr(T, goal, o.rot_weight);
        if (e.norm() < 1e-6) break;
        Eigen::MatrixXd J(6, n);
        for (int i = 0; i < n; ++i) {
            Eigen::VectorXd dz = z; dz(i) += 1e-6;
            J.col(i) = (e - PoseErr(pose(dz), goal, o.rot_weight)) / 1e-6;
        }
        Eigen::MatrixXd A = J.transpose() * J;
        A.diagonal() += damp;
        Eigen::VectorXd step = A.ldlt().solve(J.transpose() * e);
        const double m = step.head(6).cwiseAbs().maxCoeff();
        if (m > 0.17) step *= 0.17 / m;  // at most ~10 deg per iteration
        z += step;
        for (int j = 0; j < 6; ++j) z(j) = std::clamp(z(j), L.lo(j) * M_PI / 180.0, L.hi(j) * M_PI / 180.0);
        if (n == 8) { z(6) = std::clamp(z(6), -o.max_base_dx, o.max_base_dx); z(7) = std::clamp(z(7), -o.max_base_dpsi, o.max_base_dpsi); }
    }
    Result r;
    for (int j = 0; j < 6; ++j) r.q(j) = z(j) * 180.0 / M_PI;
    if (n == 8) { r.base_dx = z(6); r.base_dpsi = z(7); }
    double pe, re;
    PoseErr(pose(z), goal, o.rot_weight, &pe, &re);
    r.pos_err = pe; r.rot_err_deg = re * 180.0 / M_PI;
    r.ok = pe < o.pos_tol && r.rot_err_deg < o.rot_tol_deg;
    return r;
}

// Arm alone first; if it can't reach, arm + base. Returns the better of the two when neither reaches.
inline Result Solve(const Eigen::Isometry3d& goal, const BasePose& base, const Vec6& seed_deg, const Limits& L = DefaultLimits(),
                    const Options& o = Options()) {
    Result a = SolveN(goal, base, seed_deg, L, o, 6);
    if (a.ok || !o.allow_base) return a;
    Result b = SolveN(goal, base, a.q, L, o, 8);
    b.used_base = std::abs(b.base_dx) > 0.005 || std::abs(b.base_dpsi) > 0.5 * M_PI / 180.0;
    const double ca = a.pos_err + o.rot_weight * a.rot_err_deg * M_PI / 180.0;
    const double cb = b.pos_err + o.rot_weight * b.rot_err_deg * M_PI / 180.0;
    return (b.ok || cb < 0.8 * ca) ? b : a;
}
}  // namespace wbik
