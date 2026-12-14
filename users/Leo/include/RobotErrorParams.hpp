#pragma once
#include <array>
#include <Eigen/Core>
#include <Eigen/Geometry>

// MyCobot 280, experiment 03--05. Provisional offline filter parameters.
// SI units: rad, rad/s, s. Sensor slots follow ESP32 firmware.
namespace robot_error {
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double deg = pi/180.0;
inline constexpr double enc_hz = 20, imu_hz = 50, filter_dt = 0.02;
enum ImuSlot { ARM=0, WRIST=1, BASE=2, FOREARM=3 };
inline constexpr std::array<int,4> link_index{2,5,0,3};
inline constexpr std::array<double,4> delay_s{0.060,0.050,0.0,0.050};
inline constexpr std::array<bool,4> delay_identified{true,true,false,true};
inline constexpr std::array<bool,4> joint_update_enabled{true,true,false,true};
inline constexpr std::array<double,6> enc_static_std_deg{.03,.03,.03,.03,.04,.03};
inline constexpr double enc_dynamic_std_deg=.1;
// Conservative isotropic floor for initial offline fusion; not measured white noise.
inline constexpr std::array<double,4> imu_dynamic_std_deg{1.5,2.,1.,1.5};
// Static proposed floors in sensor coordinates; transform to residual frame before use.
inline constexpr double imu_static_std_deg[4][3]={{.10,.10,.15},{.15,.15,.20},{.10,.10,.10},{.15,.20,.15}};
inline Eigen::Matrix<double,6,6> encoderR(bool dynamic=true) {
    Eigen::Matrix<double,6,6> R=Eigen::Matrix<double,6,6>::Zero();
    for(int j=0;j<6;++j) { double s=deg*(dynamic?enc_dynamic_std_deg:enc_static_std_deg[j]); R(j,j)=s*s; }
    return R;
}
inline Eigen::Quaterniond mount(ImuSlot i) {
    // Relative orientation alignment C, estimated from I4, not absolute calibration.
    switch(i) {
        case ARM: return Eigen::Quaterniond(.526182,.490057,.488636,.494179).normalized();
        case WRIST: return Eigen::Quaterniond(-.012650,.733575,-.010448,-.679410).normalized();
        case FOREARM: return Eigen::Quaterniond(.010882,.004656,.072523,.997297).normalized();
        default: return Eigen::Quaterniond::Identity(); // BASE placeholder
    }
}
inline Eigen::Matrix3d imuR(ImuSlot i,bool dynamic=true) {
    if(dynamic) { const double s=deg*imu_dynamic_std_deg[i]; return s*s*Eigen::Matrix3d::Identity(); }
    Eigen::Matrix3d R=Eigen::Matrix3d::Zero();
    for(int k=0;k<3;++k) { double s=deg*imu_static_std_deg[i][k]; R(k,k)=s*s; }
    const Eigen::Matrix3d C=mount(i).toRotationMatrix();
    return C*R*C.transpose(); // link reference coordinates; local approximation
}
// Characterization only: do not add these to motor commands.
inline constexpr std::array<double,6> position_rmse_deg{.760,.601,.387,1.070,.612,.610};
inline constexpr std::array<double,6> max_position_error_deg{.94,.96,.73,1.61,1.41,.77};
inline constexpr std::array<double,5> relative_hysteresis_max_deg{.8947,2.0744,1.1696,.5285,.6467}; // J6 unidentified
inline constexpr std::array<double,4> drift_15min_deg{.462964,.482799,.006990,.441246};
inline constexpr std::array<double,4> drift_max_deg{.526044,.673676,.019777,.592339};
inline constexpr bool enable_scale_bias_compensation=false;
// Q and P0 intentionally unspecified: not identified by experiments.
}
