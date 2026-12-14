#pragma once
#include "RobotErrorParams.hpp"
#include <stdexcept>

// Official Elephant Robotics myCobot 280 Jetson Nano SDH table.
// Nominal model; verify hardware revision, encoder direction, and tool transform.
namespace robot_kinematics {
using JointVector=Eigen::Matrix<double,6,1>;
inline constexpr double half_pi=robot_error::pi/2;
inline constexpr std::array<double,6> d{.13122,0,0,.06340,.07505,.04560};
inline constexpr std::array<double,6> a{0,-.1104,-.096,0,0,0};
inline constexpr std::array<double,6> alpha{half_pi,0,0,half_pi,-half_pi,0};
inline constexpr std::array<double,6> offset{0,-half_pi,0,-half_pi,half_pi,0};
inline Eigen::Matrix4d dh(int j,double q) {
    if(j<0||j>=6) throw std::out_of_range("DH joint index");
    const double t=q+offset[j], c=std::cos(t), s=std::sin(t);
    const double ca=std::cos(alpha[j]), sa=std::sin(alpha[j]);
    Eigen::Matrix4d T;
    T << c,-s*ca,s*sa,a[j]*c,
         s,c*ca,-c*sa,a[j]*s,
         0,sa,ca,d[j],
         0,0,0,1;
    return T;
}
// Base -> link n, n=0..6. Input radians, translation metres.
inline Eigen::Matrix4d fk(const JointVector& q,int n=6) {
    if(n<0||n>6) throw std::out_of_range("link index");
    Eigen::Matrix4d T=Eigen::Matrix4d::Identity();
    for(int j=0;j<n;++j) T=(T*dh(j,q[j])).eval();
    return T;
}
inline Eigen::Matrix3d relativePrediction(const JointVector& ref,const JointVector& q,robot_error::ImuSlot i) {
    const int n=robot_error::link_index[i];
    const Eigen::Matrix3d A=fk(ref,n).block<3,3>(0,0);
    const Eigen::Matrix3d B=fk(q,n).block<3,3>(0,0);
    return A.transpose()*B;
}
// Raw normalized orientation quaternions, not already mounting-aligned.
inline Eigen::Matrix3d relativeMeasurement(Eigen::Quaterniond ref,Eigen::Quaterniond current,robot_error::ImuSlot i) {
    if(!ref.coeffs().allFinite()||!current.coeffs().allFinite()||ref.norm()<1e-8||current.norm()<1e-8) throw std::invalid_argument("invalid IMU quaternion");
    ref.normalize(); current.normalize();
    const Eigen::Quaterniond C=robot_error::mount(i);
    return (C*ref.conjugate()*current*C.conjugate()).normalized().toRotationMatrix();
}
}
