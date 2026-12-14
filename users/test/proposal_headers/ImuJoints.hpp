// ImuJoints.hpp - joint angles J1..J5 straight from the four IMUs (PROPOSAL, users/test)
//
// Each IMU's "aligned" quaternion is its link's rotation, written in the base frame at home:
//     al_k = M_k * (ref_k^-1 * q_k) * M_k^-1
// q_k   raw BNO055 quaternion (sensor -> that BNO's own world frame)
// ref_k raw quaternion at the tare (see RefForTare)
// M_k   mounting: base <- sensor at home
// Each BNO's own heading reference cancels in ref_k^-1 * q_k, and the mobile base's motion cancels in
// base^-1 * arm, so the joint angles do not depend on where the robot stands or faces.
// Joint axes at home (base frame): J1 +Z, J2 -Y, J3 -Y, J4 -Y, J5 +Z. Every rotation is the
// hand-written Hamilton product below.
#ifndef IMU_JOINTS_HPP
#define IMU_JOINTS_HPP
#include <array>
#include <cmath>

namespace imujoints {
using Quat = std::array<double, 4>;  // w, x, y, z
using Vec3 = std::array<double, 3>;
constexpr double kRad2Deg = 180.0 / M_PI;
constexpr Vec3 kZ = {0.0, 0.0, 1.0};
constexpr Vec3 kMinusY = {0.0, -1.0, 0.0};

inline Quat Mul(const Quat& a, const Quat& b) {  // Hamilton product a*b
    return {a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
            a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
            a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
            a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0]};
}
inline Quat Conj(const Quat& q) { return {q[0], -q[1], -q[2], -q[3]}; }
inline double Norm(const Quat& q) { return std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]); }
inline Quat Normalize(const Quat& q) { double n = Norm(q); return {q[0]/n, q[1]/n, q[2]/n, q[3]/n}; }
inline Quat AxisAngle(const Vec3& a, double deg) {
    double h = 0.5 * deg / kRad2Deg, s = std::sin(h);
    return {std::cos(h), a[0]*s, a[1]*s, a[2]*s};
}
inline Vec3 Rotate(const Quat& q, const Vec3& v) {  // q * v * q^-1
    Quat r = Mul(Mul(q, {0.0, v[0], v[1], v[2]}), Conj(q));
    return {r[1], r[2], r[3]};
}
// Angle [deg] that q turns about the unit axis a (the twist of q about a).
inline double AngleAbout(const Quat& q, const Vec3& a) {
    double qa = q[1]*a[0] + q[2]*a[1] + q[3]*a[2];
    return std::atan2(2.0*q[0]*qa, q[0]*q[0] - qa*qa) * kRad2Deg;
}
// q = AxisAngle(a1, t1) * AxisAngle(a2, t2) with a1 perpendicular to a2 (both in the parent frame at home).
// a2 is only moved by the first rotation, so t1 = angle from a2 to q(a2) about a1; then t2 from the rest.
inline void TwoAngles(const Quat& q, const Vec3& a1, const Vec3& a2, double& t1, double& t2) {
    Vec3 b = Rotate(q, a2);
    Vec3 c = {a2[1]*b[2] - a2[2]*b[1], a2[2]*b[0] - a2[0]*b[2], a2[0]*b[1] - a2[1]*b[0]};  // a2 x b
    t1 = std::atan2(a1[0]*c[0] + a1[1]*c[1] + a1[2]*c[2], a2[0]*b[0] + a2[1]*b[1] + a2[2]*b[2]) * kRad2Deg;
    t2 = AngleAbout(Mul(Conj(AxisAngle(a1, t1)), q), a2);
}

// Link rotations from encoder angles [deg] (base frame at home). Base link = identity.
inline Quat LinkArm(const double* e)     { return Mul(AxisAngle(kZ, e[0]), AxisAngle(kMinusY, e[1])); }
inline Quat LinkForearm(const double* e) { return Mul(LinkArm(e), AxisAngle(kMinusY, e[2])); }
inline Quat LinkWrist(const double* e)   { return Mul(Mul(LinkForearm(e), AxisAngle(kMinusY, e[3])), AxisAngle(kZ, e[4])); }

// Reference so that, right now, al = link (the link rotation the encoders give):  ref = q * M^-1 * link^-1 * M
inline Quat RefForTare(const Quat& q_raw, const Quat& mount, const Quat& link) {
    return Mul(Mul(Mul(Normalize(q_raw), Conj(mount)), Conj(link)), mount);
}
inline Quat Aligned(const Quat& q_raw, const Quat& ref, const Quat& mount) {
    return Mul(Mul(mount, Mul(Conj(ref), Normalize(q_raw))), Conj(mount));
}

// J1..J5 [deg] from the aligned quaternions of the base, arm (link 2), forearm (link 3) and wrist (link 5).
inline std::array<double, 5> JointsFromImus(const Quat& base, const Quat& arm, const Quat& forearm, const Quat& wrist) {
    std::array<double, 5> j{};
    TwoAngles(Mul(Conj(base), arm), kZ, kMinusY, j[0], j[1]);    // base -> arm:     J1, J2
    j[2] = AngleAbout(Mul(Conj(arm), forearm), kMinusY);          // arm -> forearm:  J3
    TwoAngles(Mul(Conj(forearm), wrist), kMinusY, kZ, j[3], j[4]); // forearm -> wrist: J4, J5
    return j;
}
// Joint speeds J1..J5 [deg/s] from the gyros (sensor frame, deg/s), the mountings, and joint angles e [deg].
// Each gyro is turned into the base frame with its link rotation; joint speed = difference along the joint axis.
inline std::array<double, 5> JointRatesFromGyros(const double* e, const Quat& m_base, const Quat& m_arm,
        const Quat& m_fore, const Quat& m_wrist, const Vec3& g_base, const Vec3& g_arm, const Vec3& g_fore, const Vec3& g_wrist) {
    const Vec3 wb = Rotate(Normalize(m_base), g_base);                       // base link = identity
    const Vec3 wa = Rotate(Mul(LinkArm(e), Normalize(m_arm)), g_arm);
    const Vec3 wf = Rotate(Mul(LinkForearm(e), Normalize(m_fore)), g_fore);
    const Vec3 ww = Rotate(Mul(LinkWrist(e), Normalize(m_wrist)), g_wrist);
    const Vec3 a2 = Rotate(AxisAngle(kZ, e[0]), kMinusY);                    // J2, J3, J4 axis
    const Vec3 a5 = Rotate(Mul(LinkForearm(e), AxisAngle(kMinusY, e[3])), kZ);
    auto d = [](const Vec3& p, const Vec3& q, const Vec3& a) { return (p[0]-q[0])*a[0] + (p[1]-q[1])*a[1] + (p[2]-q[2])*a[2]; };
    return {d(wa, wb, kZ), d(wa, wb, a2), d(wf, wa, a2), d(ww, wf, a2), d(ww, wf, a5)};
}
}  // namespace imujoints
#endif
