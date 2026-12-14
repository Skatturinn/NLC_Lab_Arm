#ifndef ROBOT_INTERFACE_HPP
#define ROBOT_INTERFACE_HPP

#include <iostream>
#include <chrono>
#include <thread>
#include <vector>
#include <array>
#include <queue>
#include <mutex>
#include <atomic>
#include <memory>
#include <cmath>
#include <algorithm>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "MyCobotDirect.hpp"
#include "ImuSensor.hpp"
#include "ImuJoints.hpp"
#include "ArmEstimator.hpp"
#include "BaseInterface.hpp"
#include "BaseEstimator.hpp"
#include "port_discovery.hpp"

// ============================================================================
// SHARED KINEMATICS MATH (HIGHLY OPTIMIZED)
// ============================================================================

// DH parameters taken from mycobot m280 elephant robotics documentation
// https://docs.elephantrobotics.com/docs/mycobot-pi-en/2-serialproduct/2.1-280/2.1.2.1%20Introduction%20of%20product%20parameters.html
// https://docs.elephantrobotics.com/docs/mycobot-pi-en/resourse/2-serialproduct/2.1-280/M5/2.1.1.1%E4%BA%A7%E5%93%81%E5%8F%82%E6%95%B0%E4%BB%8B%E7%BB%8D/SDH%E5%8F%82%E6%95%B0%E8%A1%A8.png
// Theta is the only variable, we pre compute the result from the other paramteres and create a function of theta for real time
struct DHLink {
    double ca, // cos(alpha)
	 sa, // sin(alpha) 
	 a, // length of the common normal. Assuming a revolute joint, this is the radius about previous z. (Description taken from Wiki)
	 d, // offset along previous z to the common normal
	 theta_offset;
};
// Dh parameters Wiki: https://en.wikipedia.org/wiki/Denavit%E2%80%93Hartenberg_parameters

static constexpr DHLink LINKS[6] = {
    { 0.0,  1.0,  0.0,      0.13122,  0.0 },            // J1: alpha = 90
    { 1.0,  0.0, -0.1104,   0.0,     -M_PI / 2.0 },     // J2: alpha = 0
    { 1.0,  0.0, -0.096,    0.0,      0.0 },            // J3: alpha = 0
    { 0.0,  1.0,  0.0,      0.0634,  -M_PI / 2.0 },     // J4: alpha = 90
    { 0.0, -1.0,  0.0,      0.07505,  M_PI / 2.0 },     // J5: alpha = -90
    { 1.0,  0.0,  0.0,      0.0456,   0.0 }             // J6: alpha = 0
};

inline Eigen::Matrix4d GetTransform(double q_deg, const DHLink& link) {
	// Takes in the angle from the servo in degrees and the respective parameters of that link
    double theta = (q_deg * M_PI / 180.0) + link.theta_offset;
    double ct = std::cos(theta);
    double st = std::sin(theta);
    
    Eigen::Matrix4d T;
    T << ct, -st * link.ca,  st * link.sa, link.a * ct,
         st,  ct * link.ca, -ct * link.sa, link.a * st,
         0,   link.sa,       link.ca,      link.d,
         0,   0,             0,            1;
    return T;
}

inline std::array<double, 4> ComputeDhQuaternion2(double q1_deg, double q2_deg) {
    static const Eigen::Quaterniond q_home = [] {
        Eigen::Matrix4d T = GetTransform(0.0, LINKS[0]) * GetTransform(0.0, LINKS[1]);
        Eigen::Quaterniond q(T.block<3, 3>(0, 0));
        q.normalize();
        return q;
    }();

    Eigen::Matrix4d T_curr = GetTransform(q1_deg, LINKS[0]) * GetTransform(q2_deg, LINKS[1]);
    Eigen::Quaterniond q_curr(T_curr.block<3, 3>(0, 0));
    q_curr.normalize();

    Eigen::Quaterniond q_rel = q_curr * q_home.conjugate();
    q_rel.normalize(); 
    if (q_rel.w() < 0.0) q_rel.coeffs() *= -1.0; 
    
    return { q_rel.w(), q_rel.x(), q_rel.y(), q_rel.z() };
}

inline std::array<double, 4> ComputeDhQuaternion5(const Eigen::Matrix<double, 6, 1>& enc_deg) {
    static const Eigen::Quaterniond q_home = [] {
        Eigen::Matrix4d T = GetTransform(0.0, LINKS[0]) * GetTransform(0.0, LINKS[1]) *
                            GetTransform(0.0, LINKS[2]) * GetTransform(0.0, LINKS[3]) *
                            GetTransform(0.0, LINKS[4]);
        Eigen::Quaterniond q(T.block<3, 3>(0, 0));
        q.normalize();
        return q;
    }();

    Eigen::Matrix4d T_curr = GetTransform(enc_deg(0), LINKS[0]) * GetTransform(enc_deg(1), LINKS[1]) *
                             GetTransform(enc_deg(2), LINKS[2]) * GetTransform(enc_deg(3), LINKS[3]) *
                             GetTransform(enc_deg(4), LINKS[4]);

    Eigen::Quaterniond q_curr(T_curr.block<3, 3>(0, 0));
    q_curr.normalize(); 

    Eigen::Quaterniond q_rel = q_curr * q_home.conjugate();
    q_rel.normalize(); 
    if (q_rel.w() < 0.0) q_rel.coeffs() *= -1.0; 
    
    return { q_rel.w(), q_rel.x(), q_rel.y(), q_rel.z() };
}

inline Eigen::Matrix4d ForwardKinematics(const Eigen::Matrix<double, 6, 1>& q_deg) {
    return GetTransform(q_deg(0), LINKS[0]) * GetTransform(q_deg(1), LINKS[1]) *
           GetTransform(q_deg(2), LINKS[2]) * GetTransform(q_deg(3), LINKS[3]) *
           GetTransform(q_deg(4), LINKS[4]) * GetTransform(q_deg(5), LINKS[5]);
}

// ============================================================================
// DATA STRUCTURES
// ============================================================================

struct MotorCommand {
    mycobot::Angles angles;
    int speed;
};

struct RobotState {
    mycobot::Angles raw_encoders = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    mycobot::Angles ukf_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // EKF link angles theta (name kept for existing code)
    mycobot::Angles motor_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // EKF motor side theta - s*b/2 (what the encoders should read)
    mycobot::Angles joint_velocities = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    
    std::array<double, 4> raw_imu_q2 = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 4> raw_imu_q5 = {1.0, 0.0, 0.0, 0.0};

    std::array<double, 5> imu_joint_angles{};                     // J1..J5 measured by the IMUs [deg]
    uint32_t imu_packet_ms = 0;                                   // ESP32 clock (ms since its boot) of that IMU packet
    // The move command being carried out (the filter does not use it; for logging and MoveAndWait)
    bool cmd_active = false;
    int cmd_speed = 0;
    mycobot::Angles cmd_target = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, 5> gyro_joint_speeds{};                    // J1..J5 speeds from the gyros [deg/s]
    // EKF drift states, per IMU (ARM, FOREARM, WRIST)
    std::array<double, 3> imu_heading_drift{};  // psi: heading drift of the IMU since the tare [deg]
    std::array<double, 3> imu_tilt_error{};     // c: tilt error of the IMU about the J2-J4 axis [deg]
    std::array<double, 3> backlash{};           // b2..b4: backlash width of J2..J4 [deg]
    std::array<bool, 3> imu_rejected{};      // this packet the IMU's orientation was too far off to use (filter gate)
    std::array<bool, 3> imu_disagrees{};     // rejected for 0.5 s straight: heading snap or IMU fault. Stays set
                                             // until the next tare (CalibrateImus / Home); nothing is re-tared
    std::array<bool, sensor::NUM_IMUS> imu_missing{};             // IMU not answering right now (last reading held)
    std::array<bool, sensor::NUM_IMUS> imu_needs_recalibration{}; // IMU was restarted: call CalibrateImus()

    Eigen::Vector3d cartesian_pos = Eigen::Vector3d::Zero(); 
    Eigen::Quaterniond cartesian_orientation = Eigen::Quaterniond::Identity(); 

    // Mobile base (cart Pi over USB, BaseInterface.hpp). All zero / false when the base is not started.
    bool base_connected = false;             // telemetry received within the last 0.3 s
    std::array<int32_t, 4> base_counts{};    // encoder counts of pin pairs (5,6) (17,27) (20,21) (23,24); 3200 = 1 wheel turn
    int base_pwm_left = 0, base_pwm_right = 0;  // PWM the Pi applied (after its ramp), -100..100
    uint8_t base_status = 0;                 // bit0 Pi watchdog timed out, bit1 braking
    long base_packets = 0, base_lost = 0;    // telemetry packets received / missing

    // Mobile base pose (BaseEstimator.hpp: base IMU + wheel encoders + stops). World frame = where the cart was
    // when Start() ran: x forward, z up. All in the ARM BASE frame (cart forward = arm base +x).
    bool base_state_valid = false;
    Eigen::Vector3d base_pos = Eigen::Vector3d::Zero();                        // [m] (z stays 0: flat floor)
    Eigen::Quaterniond base_orientation = Eigen::Quaterniond::Identity();      // heading from the gyro, roll/pitch from the base IMU
    double base_heading_deg = 0.0, base_roll_deg = 0.0, base_pitch_deg = 0.0;
    double base_speed = 0.0;              // [m/s] forward
    Eigen::Vector3d base_velocity = Eigen::Vector3d::Zero();                   // [m/s] in the world frame
    double base_accel = 0.0;              // [m/s^2] forward, IMU with its bias removed
    double base_yaw_rate_dps = 0.0;       // [deg/s] gyro with its bias removed
    double base_accel_bias = 0.0, base_gyro_bias_dps = 0.0;                   // learned at every stop
    bool base_still = false;              // PWM 0 and wheels still for 0.3 s (zero-velocity update active)
    double base_wheel_speed = 0.0;        // [m/s] back wheels alone (diagnostics)

    // End effector in the WORLD frame = base pose * forward kinematics (cartesian_pos / _orientation are in the arm
    // base frame). Equal to the arm-frame values when the base is not running.
    Eigen::Vector3d ee_world_pos = Eigen::Vector3d::Zero();
    Eigen::Quaterniond ee_world_orientation = Eigen::Quaterniond::Identity();
};


// ============================================================================
// HARDWARE INTERFACE
// ============================================================================
// What Start() brings up. Each part is optional; all on by default.
//   RobotInterface::StartOptions o; o.base = false; robot.Start(o);   // arm + IMUs only
struct RobotStartOptions {
    bool arm = true;             // myCobot serial + IO thread (encoders, commands)
    bool imus = true;            // ESP32 IMUs (without them the estimator runs on the encoders alone)
    bool base = true;            // cart Pi link + BaseInterface thread. Missing Pi = warning, not an error
    bool calibrate_imus = true;  // IMU calibration sweep (moves the arm) instead of a plain tare
    std::string base_port = "/dev/ttyGS0";  // Jetson USB-C device port; the Pi sees it as /dev/ttyACM0
    bool init_gripper = true;    // send the claw its init (0x38) at Start; it can move the claw, so false keeps a held cube
};

class RobotInterface {
private:
    mycobot::MyCobotDirect robot_;
    std::unique_ptr<sensor::ImuMultiplexer> imu_mux_;
    ArmEstimator estimator_; // EKF + gyro joint state, its own 100 Hz thread (ArmEstimator.hpp)
    base::BaseInterface base_; // mobile base: commands to the cart Pi at 50 Hz + its encoder telemetry (own thread)
    bool arm_on_ = false, imus_on_ = false, base_on_ = false;  // what Start() started

    // Base estimator thread (100 Hz): BaseEstimator fed by the base IMU (ESP32 slot 2) and the wheel telemetry.
    std::thread base_est_thread_;
    std::atomic<bool> base_est_running_{false};
    std::mutex base_state_mutex_;
    struct BaseOut {
        bool valid = false; double x = 0, y = 0, psi = 0, v = 0, a = 0, r = 0, ba = 0, bg = 0, roll = 0, pitch = 0, vw = 0;
        bool still = false;
    } base_out_;
    double base_imu_lag_s_ = 0.045;  // BNO055 linear acceleration trails the wheels by ~45 ms (measured 2026-12-14)
public:
    bool base_level_at_start = true;  // zero the base IMU's roll / pitch at Start() (set false on a known slope)
private:

    // Base IMU: its -z axis is cart forward, +y is up (kImuMount[2] maps sensor -> arm base frame). The BNO055
    // quaternion (sensor -> gravity-aligned world) gives the base tilt; heading comes from the filter.
    static void BaseTilt(const std::array<double, 4>& q_sensor, const imujoints::Quat& mount, double& roll, double& pitch) {
        const Eigen::Matrix3d R_ws = Eigen::Quaterniond(q_sensor[0], q_sensor[1], q_sensor[2], q_sensor[3]).normalized().toRotationMatrix();
        const Eigen::Matrix3d M = Eigen::Quaterniond(mount[0], mount[1], mount[2], mount[3]).normalized().toRotationMatrix();
        const Eigen::Matrix3d R_wb = R_ws * M.transpose();   // base frame -> gravity-aligned world
        pitch = std::asin(std::max(-1.0, std::min(1.0, -R_wb(2, 0))));
        roll = std::atan2(R_wb(2, 1), R_wb(2, 2));
    }

    void BaseEstimatorThread() {
        BaseEstimator f;
        const auto interval = std::chrono::milliseconds(10);
        auto next = std::chrono::steady_clock::now(), last = next;
        uint32_t last_esp = 0; long last_pkt = -1; double last_pos = 0, last_pi = 0, v_wheel = 0;
        double a_meas = 0, r_meas = 0, still_since = 0, a_sum = 0; int a_n = 0;
        // Tilt tare: the cart is assumed level when Start() runs, so the base IMU's roll / pitch at that moment
        // (mounting tilt + BNO tilt error, +2.6 / -3.0 deg on 2026-12-14) is subtracted from then on.
        double roll_sum = 0, pitch_sum = 0, roll0 = 0, pitch0 = 0; int tilt_n = 0;
        bool init = false;
        const double t0 = std::chrono::duration<double>(next.time_since_epoch()).count();
        while (base_est_running_) {
            next += interval;
            std::this_thread::sleep_until(next);
            const auto now = std::chrono::steady_clock::now();
            const double t = std::chrono::duration<double>(now.time_since_epoch()).count() - t0;
            const double dt = std::chrono::duration<double>(now - last).count();
            last = now;
            double roll = 0, pitch = 0;
            if (imu_mux_) {  // newest base IMU sample
                auto& m = imu_mux_->imu_array[2];
                const uint32_t esp = m.GetTimestamp();
                if (esp != last_esp) {
                    last_esp = esp;
                    a_meas = -m.GetAccelZ();                         // forward = sensor -z
                    r_meas = m.GetGyro()[1] * M_PI / 180.0;          // yaw rate = gyro about sensor +y (up)
                    if (!init) { a_sum += a_meas; ++a_n; }
                }
                BaseTilt(m.GetNormalizedQuaternion(), kImuMount[2], roll, pitch);
                if (!init) { roll_sum += roll; pitch_sum += pitch; ++tilt_n; }
                roll -= roll0; pitch -= pitch0;
            }
            const base::Telemetry tel = base_.Odometry();
            if (!init) {  // first 0.5 s: standing still, average the forward accel as the starting bias
                if (t < 0.5 || !tel.valid) continue;
                f.Init(a_n ? a_sum / a_n : 0.0);
                if (tilt_n && base_level_at_start) { roll0 = roll_sum / tilt_n; pitch0 = pitch_sum / tilt_n; }
                init = true;
                last_pos = base::ForwardMeters(tel); last_pi = tel.pi_ms; last_pkt = tel.packets;
                continue;
            }
            f.Predict(a_meas, r_meas, dt);
            bool still = false;
            if (tel.valid && tel.packets != last_pkt) {  // new wheel packet(s)
                const double pos = base::ForwardMeters(tel);
                if (tel.pi_ms > last_pi) v_wheel = (pos - last_pos) / ((tel.pi_ms - last_pi) / 1000.0);
                last_pos = pos; last_pi = tel.pi_ms; last_pkt = tel.packets;
                const bool cmd_zero = tel.pwm_left == 0 && tel.pwm_right == 0;
                if (!cmd_zero || std::abs(v_wheel) > 0.01) still_since = t;
                still = cmd_zero && t - still_since > 0.3;
                f.UpdateWheelSpeed(v_wheel);
                if (still) f.UpdateStill(r_meas);
            } else {
                still = base_out_.still;
            }
            std::lock_guard<std::mutex> l(base_state_mutex_);
            base_out_ = {true, f.x(0), f.x(1), f.x(2), f.x(3), f.Accel(a_meas), r_meas - f.x(5), f.x(4), f.x(5),
                         roll, pitch, v_wheel, still};
        }
    }

    // IMU joint angles (ImuJoints.hpp). Slots: 0 ARM (link 2), 1 WRIST (link 5), 2 BASE, 3 FOREARM (link 3).
    // Mountings base <- sensor at home. Measured 2026-12-13 (users/test/MOUNT_CALIBRATION_PROPOSAL.md:
    // build/mount_cal_sweep + tools/mount_fit.py --j2-gain --backlash on logs/mount_cal2.csv, after the forearm
    // IMU re-fit and shell screwed down). Corrections to the nominal 90-degree mountings: ARM 3.0, WRIST 3.7,
    // FOREARM 3.3 deg (+-0.5). BASE is the nominal value: its heading cannot be measured and it cancels in the tare.
    // Nominal: ARM {0,1,0,0}  WRIST {0,0,0.7071,0.7071}  BASE {0.5,0.5,-0.5,-0.5}  FOREARM {0.5,0.5,-0.5,0.5}.
    // Re-measure after any IMU is moved or re-fitted.
    const imujoints::Quat kImuMount[sensor::NUM_IMUS] = {{0.0233, 0.9997, 0.0082, -0.0084},   // ARM
                                                         {0.0115, 0.0267, -0.7168, -0.6967},  // WRIST
                                                         {0.5, 0.5, -0.5, -0.5},              // BASE
                                                         {0.5193, 0.4853, -0.4868, 0.5078}};  // FOREARM
    std::mutex imu_ref_mutex_;
    std::array<imujoints::Quat, sensor::NUM_IMUS> imu_ref_{}; // raw quaternion of each IMU at the last tare
    bool imu_ref_set_ = false;
    // Dual Thread Variables
    std::thread io_thread_;
    std::atomic<bool> keep_running_{false};
    std::atomic<bool> repower_request_{false};  // set by MoveAndWait, served by the IO thread
    std::atomic<int> gripper_request_{-1};       // 0-100 to send (served by the IO thread), -1 = nothing
    std::atomic<bool> gripper_init_request_{true};  // init the gripper once (0x38) when the IO thread starts
    std::atomic<int> gripper_speed_{50};

    // Command State
    std::queue<MotorCommand> command_queue_;
    std::mutex queue_mutex_;
    std::atomic<bool> active_command_{false};
    mycobot::Angles target_angles_;
    int target_speed_ = 0;
    std::mutex target_state_mutex_;

    // Cross-Thread Encoder Data
    std::mutex encoder_mutex_;
    mycobot::Angles latest_encoders_;
    std::chrono::steady_clock::time_point latest_encoders_time_; // when GetAngles returned them
	bool new_encoder_data_ready_ = false;
    std::atomic<bool> is_initialized_{false};

    // Final API State
    RobotState current_state_;
    std::mutex state_mutex_;

    // Slow Thread (20Hz): Writes commands and reads blocking serial bus
    void EncoderCommandThread() {
		// we create the interval for the thread loop to be 20hz
        const auto interval = std::chrono::milliseconds(50); 
		// we clock run time start
		auto next_time = std::chrono::steady_clock::now();
        while (keep_running_) {
			// we iterate next time
			next_time += interval;
			// Computation
			bool sent_command = false;

			mycobot::Angles encoders;
			if (gripper_init_request_.exchange(false)) {
				robot_.InitGripper();
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
			}
			if (const int g = gripper_request_.exchange(-1); g >= 0) {
				robot_.SetGripperValue(g, gripper_speed_);
				std::this_thread::sleep_for(std::chrono::milliseconds(30));  // don't send the next request back-to-back
			}
			if (repower_request_.exchange(false)) {  // MoveAndWait: servos did not respond (only this thread uses the port)
				robot_.PowerOn();
				std::this_thread::sleep_for(std::chrono::milliseconds(500));
			}
			bool valid = robot_.GetAngles(encoders); // we read first
			const auto read_time = std::chrono::steady_clock::now();
			if (valid) {
				std::lock_guard<std::mutex> lock(encoder_mutex_);
				latest_encoders_ = encoders;
				latest_encoders_time_ = read_time;
				new_encoder_data_ready_ = true;
			}
			if (valid) estimator_.PushEncoders(encoders, read_time); // the estimator thread applies it
            
            { // then write
                std::lock_guard<std::mutex> lock(queue_mutex_); // lock queue mutex
                if (!command_queue_.empty()) { // read command queue
                    MotorCommand next_cmd = command_queue_.front(); // take first command
                    command_queue_.pop(); // remove command
                    robot_.WriteAngles(next_cmd.angles, next_cmd.speed); // send command to robot by API
                    
                    std::lock_guard<std::mutex> target_lock(target_state_mutex_); // lock target
                    target_angles_ = next_cmd.angles; // write angles
                    target_speed_ = next_cmd.speed; // write speed
                    active_command_ = true; // what is this for?
                    sent_command = true; // local scope, we skip
                }
            }





			// sleep until close to next time
			 
			auto sleep_time = next_time - std::chrono::milliseconds(2);
			// we sleep to safe resources, let the hardware rest.
            if (std::chrono::steady_clock::now() < sleep_time) {
				std::this_thread::sleep_until(sleep_time);
			}
			// we boot up and start running until next time.
			while (std::chrono::steady_clock::now() < next_time) {}
		}
    }

    // Called by the estimator thread (100 Hz) after every filter step: command bookkeeping + RobotState.
    void OnEstimate(const ArmEstimator::Output& o) {
        // Command bookkeeping only (MoveAndWait waits for active_command_ to clear); the filter does not use it.
        // Done when every motor-side angle (what the servos aim for) is within 1 deg of the target.
        mycobot::Angles local_target{};
        int local_speed = 0;
        const bool is_active = active_command_;
        if (is_active) {
            {
                std::lock_guard<std::mutex> target_lock(target_state_mutex_);
                local_target = target_angles_;
                local_speed = target_speed_;
            }
            double max_err = 0.0;
            for (int i = 0; i < 6; i++) max_err = std::max(max_err, std::abs(local_target[i] - o.motor_deg[i]));
            if (max_err <= 1.5) active_command_ = false;  // same 1.5 deg as MoveAndWait (servos stop up to ~1.5 deg short)
        }

        // Forward kinematics on the link angles theta: where the arm really is
        Eigen::Matrix<double, 6, 1> th;
        for (int i = 0; i < 6; i++) th(i) = o.link_deg[i];
        const Eigen::Matrix4d fk = ForwardKinematics(th);
        Eigen::Quaterniond rot(fk.block<3, 3>(0, 0));
        rot.normalize();
        std::array<double, 4> q_imu2{1.0, 0.0, 0.0, 0.0}, q_imu5{1.0, 0.0, 0.0, 0.0};
        if (imu_mux_) {
            q_imu2 = imu_mux_->imu_array[0].GetAlignedQuaternion();
            q_imu5 = imu_mux_->imu_array[1].GetAlignedQuaternion();
        }

        std::lock_guard<std::mutex> lock(state_mutex_);
        if (o.new_encoders) current_state_.raw_encoders = o.encoders;
        current_state_.ukf_angles = o.link_deg;
        current_state_.motor_angles = o.motor_deg;
        current_state_.joint_velocities = o.speed_dps;
        current_state_.cmd_active = is_active;
        current_state_.cmd_speed = local_speed;
        if (is_active) current_state_.cmd_target = local_target;
        current_state_.raw_imu_q2 = q_imu2;
        current_state_.raw_imu_q5 = q_imu5;
        if (o.imu_step) {
            current_state_.imu_joint_angles = o.imu_joint_deg;
            current_state_.imu_packet_ms = o.imu_packet_ms;
            current_state_.gyro_joint_speeds = o.gyro_dps;
            current_state_.imu_rejected = o.imu_rejected;
        }
        current_state_.imu_heading_drift = o.heading_drift;
        current_state_.imu_tilt_error = o.tilt_error;
        current_state_.backlash = o.backlash;
        current_state_.imu_disagrees = o.imu_disagrees;
        for (int k = 0; imu_mux_ && k < sensor::NUM_IMUS; ++k) {
            current_state_.imu_missing[k] = imu_mux_->imu_array[k].IsMissing();
            current_state_.imu_needs_recalibration[k] = imu_mux_->imu_array[k].NeedsRecalibration();
        }
        current_state_.cartesian_pos = fk.block<3, 1>(0, 3);
        current_state_.cartesian_orientation = rot;
        is_initialized_ = true;  // the first call comes after the first encoder reading
    }

    // Sends one move through the command queue and waits until every encoder is within 1.5 deg
    // of the target and the command is finished. Returns false on timeout.
    // Needed because SendAngleCommand() only queues the move: the IO thread sends the next queued
    // command every loop (50 ms) without waiting for the previous move to finish.
    // 2026-12-14: resends the target every 2 s (the arm can drop a command, e.g. right after power-on), and if no
    // joint has moved after 3 s asks the IO thread to send power-on again (PowerOn() returns silently even when the
    // servos never confirm).
    bool MoveAndWait(const mycobot::Angles& target, int speed, double timeout_s) {
        SendAngleCommand(target, speed); // thread-safe queue instead of direct serial writes
        auto start_time = std::chrono::steady_clock::now();
        auto last_send = start_time, there_since = start_time;
        const mycobot::Angles enc0 = GetState().raw_encoders;
        bool repowered = false;
        double err0 = 0;  // how far from the target at the start
        for (int i = 0; i < 6; ++i) err0 = std::max(err0, std::abs(enc0[i] - target[i]));
        mycobot::Angles enc_prev = enc0;
        auto still_since = start_time;
        while (std::chrono::steady_clock::now() - start_time < std::chrono::duration<double>(timeout_s)) {
            RobotState state = GetState();
            const auto now = std::chrono::steady_clock::now();
            double moved = 0;
            for (int i = 0; i < 6; ++i) moved = std::max(moved, std::abs(state.raw_encoders[i] - enc0[i]));
            // re-send power-on only if the arm was clearly away from the target and did not move (servos off)
            if (!repowered && err0 > 5.0 && moved < 0.5 && now - start_time > std::chrono::seconds(3)) {
                std::cerr << "Arm not moving 3 s after the command: sending power-on again." << std::endl;
                repower_request_ = true;
                repowered = true;
            }
            if (now - last_send > std::chrono::seconds(2)) { SendAngleCommand(target, speed); last_send = now; }
            // arrived = every encoder within 2.5 deg for 0.5 s, or every encoder within 5 deg and the arm has stopped
            // (< 0.2 deg change) for 1 s. The servos park up to ~1.6 deg off (dead-band) and do not move for a
            // smaller correction: with the old 1.5 deg check, Home() from home timed out (2026-12-14).
            double err = 0, step = 0;
            for (int i = 0; i < 6; ++i) {
                err = std::max(err, std::abs(state.raw_encoders[i] - target[i]));
                step = std::max(step, std::abs(state.raw_encoders[i] - enc_prev[i]));
            }
            if (step > 0.2) { still_since = now; enc_prev = state.raw_encoders; }
            const bool there = err <= 2.5;
            const bool stopped_near = err <= 5.0 && now - still_since > std::chrono::seconds(1);
            if (!there) there_since = now;
            if ((there && now - there_since > std::chrono::milliseconds(500)) || stopped_near) { active_command_ = false; return true; }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return false;
    }

    void PrintImuCalibration(const char* when) {
        static const char* names[sensor::NUM_IMUS] = {"ARM", "WRIST", "BASE", "FOREARM"};
        std::cout << "  IMU calibration " << when << " (sys/gyro/accel/mag, 0-3):";
        for (int i = 0; i < sensor::NUM_IMUS; ++i) {
            uint8_t c = imu_mux_->imu_array[i].GetCalibration();
            std::cout << "  " << names[i] << " " << (c >> 6) << "/" << ((c >> 4) & 3) << "/" << ((c >> 2) & 3) << "/" << (c & 3);
        }
        std::cout << std::endl;
    }

public:
    bool use_gyro_speed = true;  // feed the gyro joint speeds to the filter (set before Start)
    ArmEstimator& Estimator() { return estimator_; }  // settings / tuning before Start()
    RobotInterface() = default;
    ~RobotInterface() { Stop(); }

    // IMU calibration sweep. Since 2026-12-13 the BNO055s run in IMUPLUS (accelerometer + gyro, no magnetometer):
    // in NDOF the uncalibrated magnetometers snapped headings by 30-170 deg after boot and -42 deg mid-run.
    // IMUPLUS needs every gyro calibrated (level 3, reached when still) and the ARM, WRIST and FOREARM
    // accelerometers (level 3 after several orientations; the BASE never tilts, so it can't). Until a chip's
    // accelerometer is calibrated it may change its offsets mid-run and its tilt jumps (forearm ~10 deg,
    // 2026-12-13). The 12 poses repeat until that is reached (max_passes, ~1 min each at speed 10), the ESP32
    // saves the offsets (restored at every boot from then on), then tare. Ends at home.
    void CalibrateImus(int speed = 10, int min_passes = 1, int max_passes = 4) {
        if (!imu_mux_ || !arm_on_) { std::cerr << "CalibrateImus needs the arm and the IMUs (Start options)." << std::endl; return; }
        static const mycobot::Angles poses[] = {
            {0, 0, 0, 0, 0, 0},     {30, 0, 0, 0, 0, 0},   {-30, 0, 0, 0, 0, 0},       {0, 0, 25, 0, 0, 0},
            {0, 0, -25, 0, 0, 0},   {0, 20, 0, 0, 0, 0},   {0, 0, 0, -40, 0, 0},       {0, 0, 0, 0, 45, 0},
            {30, 10, -10, 20, -30, 0}, {-30, -15, 20, -25, 35, 0}, {15, 20, -35, 30, 40, 0}, {0, 0, 0, 0, 0, 0},
            // large tilts held still: the BNO055 accelerometers only reach level 3 after these (logs 2026-12-13)
            {0, 35, 0, 0, 0, 0},    {0, -35, 0, 0, 0, 0},  {0, 0, 35, 0, 0, 0},        {0, 0, -35, 0, 0, 0},
            {0, 30, 30, 0, 0, 0},   {0, -30, -30, 0, 0, 0}, {0, 0, 0, 40, 0, 0},       {0, 0, 0, 0, 0, 0}};
        auto gyro = [&](int k) { return (imu_mux_->imu_array[k].GetCalibration() >> 4) & 3; };
        auto acc = [&](int k) { return (imu_mux_->imu_array[k].GetCalibration() >> 2) & 3; };
        bool acc_done[sensor::NUM_IMUS] = {false, false, true, false};  // slot 2 = BASE: can't be calibrated
        auto all_done = [&]() {
            for (int k = 0; k < sensor::NUM_IMUS; k++)
                if (!imu_mux_->imu_array[k].IsMissing() && (gyro(k) < 3 || !acc_done[k])) return false;
            return true;
        };
        bool acc_saved[sensor::NUM_IMUS] = {false, false, true, false};
        std::cout << "IMU calibration sweep: 20 poses at speed " << speed << ", until the gyros and the arm/wrist/"
                  << "forearm accelerometers are calibrated (max " << max_passes << " passes). KEEP CLEAR OF THE ARM."
                  << std::endl;
        PrintImuCalibration("before");
        int pass = 0;
        while (pass < max_passes) {
            ++pass;
            for (const auto& pose : poses) {
                if (!MoveAndWait(pose, speed, 30.0)) std::cerr << "  Pose not reached within 30 s, continuing." << std::endl;
                std::this_thread::sleep_for(std::chrono::seconds(2));  // accel calibration needs still poses
                // Save as soon as an accelerometer reaches 3 (it can drop back to 1 later). The ESP32 keeps the
                // parts saved earlier. The save restarts the fusion, harmless here: the tare comes at the end.
                bool save = false;
                for (int k = 0; k < sensor::NUM_IMUS; k++) {
                    acc_done[k] = acc_done[k] || acc(k) == 3;
                    if (acc(k) == 3 && !acc_saved[k]) save = true;
                }
                if (save && imu_mux_->RequestCalibrationSave()) {
                    for (int k = 0; k < sensor::NUM_IMUS; k++) acc_saved[k] = acc_saved[k] || acc(k) == 3;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
                }
            }
            std::this_thread::sleep_for(std::chrono::seconds(2)); // gyro calibration happens while still
            std::cout << "  pass " << pass << ": gyro/accel ARM " << gyro(0) << "/" << acc(0) << " WRIST " << gyro(1)
                      << "/" << acc(1) << " BASE " << gyro(2) << "/-" << " FOREARM " << gyro(3) << "/" << acc(3) << std::endl;
            if (pass >= min_passes && all_done()) break;
            if (pass == 2 && !all_done()) std::cout << "  (still calibrating; each pass ~1 min)" << std::endl;
        }
        if (!all_done()) std::cerr << "IMU WARNING: not every gyro/accelerometer reached calibration level 3; "
                                      "only the calibrated parts are saved." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(2)); // let the IMU fusion settle with the arm still
        PrintImuCalibration("after");
        // Save the calibration so the next boot starts from it (ESP32 firmware, 2026-12-11). The save restarts
        // each IMU's fusion, so wait for it to settle again before the tare.
        if (imu_mux_->RequestCalibrationSave()) std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        TareImusFromEncoders();
        for (auto& imu : imu_mux_->imu_array) imu.ClearRecalibration();
    }

    // Tares the arm and wrist IMUs so they match the current encoder angles (was inline in Start()).
    void TareImusFromEncoders() {
        if (!imu_mux_) return;  // IMUs not started
        RobotState state = GetState();
        std::array<double, 4> expected_q2 = ComputeDhQuaternion2(state.raw_encoders[0], state.raw_encoders[1]);

        Eigen::Matrix<double, 6, 1> enc_vec;
        for(int i = 0; i < 6; ++i) enc_vec(i) = state.raw_encoders[i];
        std::array<double, 4> expected_q5 = ComputeDhQuaternion5(enc_vec);

        imu_mux_->imu_array[0].TareQuat(expected_q2);
        imu_mux_->imu_array[1].TareQuat(expected_q5);

        // References for the IMU joint angles: chosen so that right now the IMU angles equal the encoders.
        const double* e = state.raw_encoders.data();
        const imujoints::Quat link[sensor::NUM_IMUS] = {imujoints::LinkArm(e), imujoints::LinkWrist(e),
                                                        {1.0, 0.0, 0.0, 0.0}, imujoints::LinkForearm(e)};
        {
            std::lock_guard<std::mutex> lock(imu_ref_mutex_);
            for (int k = 0; k < sensor::NUM_IMUS; ++k)
                imu_ref_[k] = imujoints::RefForTare(imu_mux_->imu_array[k].GetNormalizedQuaternion(), kImuMount[k], link[k]);
            imu_ref_set_ = true;
            estimator_.SetReferences(imu_ref_);  // the IMUs are used from now on; heading drift / tilt error restart at 0
        }
        std::cout << "Dynamically tared IMUs to current encoder positions." << std::endl;
    }

    using StartOptions = RobotStartOptions;  // what Start() brings up (defined above the class)
    int Start(bool calibrate_imus) { StartOptions o; o.calibrate_imus = calibrate_imus; return Start(o); }

    int Start(const StartOptions& opt = StartOptions()) {
        // 0. PORTS: the fixed by-id links; scan (shared port_discovery) only if a needed one is missing
        std::string arm_port, imu_port;
        {
            std::error_code ec;
            const bool arm_ok = fs::exists(ARM_BY_ID_PORT, ec), imu_ok = fs::exists(IMU_BY_ID_PORT, ec);
            if ((opt.arm && !arm_ok) || (opt.imus && !imu_ok)) {
                const RobotPorts ports = autoDiscoverDevices();
                arm_port = ports.arm_port; imu_port = ports.imu_port;
            } else {
                if (opt.arm) arm_port = ARM_BY_ID_PORT;
                if (opt.imus) imu_port = IMU_BY_ID_PORT;
            }
        }
        if ((opt.arm && arm_port.empty()) || (opt.imus && imu_port.empty())) {
            std::cerr << "Failed to discover necessary ports:" << (opt.arm && arm_port.empty() ? " arm" : "")
                      << (opt.imus && imu_port.empty() ? " IMUs" : "") << std::endl;
            return 1;
        }

        // 1. IMUs
        if (opt.imus) {
            imu_mux_ = std::make_unique<sensor::ImuMultiplexer>(imu_port, B500000); // we make a pointer on the heap for our IMU class
            imu_mux_->Start(); // starts the IMU thread loop serial read
            std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Wait IMU thread to spin up properly
            imu_mux_->imu_array[0].SetMountingRotation(0.0, 1.0, 0.0, 0.0); // 180 degree rotation about x axis
            // Wrist IMU (replaced 2026-12-01). Measured with joint moves: at home the sensor's
            // x points backward (-X base), y points up (+Z base), z points left (+Y base),
            // i.e. 180 deg about the (0,1,1)/sqrt2 axis. The old wrist IMU was (0.7071, -0.7071, 0, 0).
            imu_mux_->imu_array[1].SetMountingRotation(0.0, 0.0, 0.7071, 0.7071);
            imus_on_ = true;
        }

        // 2. ARM
        gripper_init_request_ = opt.init_gripper;
        if (opt.arm) {
            if (!robot_.Connect(arm_port, B1000000)) { // We connect through our MyCobotDirect api which mimcs allows us to set our own serial port
                std::cerr << "Failed to connect to MyCobot on port " << arm_port << std::endl;
                return 1;
            }
            robot_.PowerOn();
            std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // wait for arm to boot up
            arm_on_ = true;
        }

        // 3. MOBILE BASE: starts by sending brake at 50 Hz (the Pi's watchdog needs a steady stream)
        if (opt.base) {
            if (base_.Start(opt.base_port)) {
                for (int i = 0; i < 50 && !base_.Odometry().valid; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
                if (base_.Odometry().valid) {
                    base_on_ = true;
                    std::cout << "Mobile base connected on " << opt.base_port << " (telemetry arriving)." << std::endl;
                    base_est_running_ = true;  // base pose: wheels + base IMU (wheels + stops only if the IMUs are off)
                    base_est_thread_ = std::thread(&RobotInterface::BaseEstimatorThread, this);
                } else {
                    std::cerr << "BASE WARNING: no telemetry from the cart Pi on " << opt.base_port
                              << " (is 261214_serial_teleop running on the Pi?). Continuing without the base." << std::endl;
                    base_.Stop();
                }
            } else {
                std::cerr << "BASE WARNING: cannot open " << opt.base_port << ". Continuing without the base." << std::endl;
            }
        }

        // 4. ARM THREADS: IO (encoders, commands) and the estimator (EKF; encoders only when the IMUs are off)
        if (arm_on_ && !keep_running_) {
            keep_running_ = true;
            io_thread_ = std::thread(&RobotInterface::EncoderCommandThread, this); // We start the arm thread
            estimator_.use_gyro = use_gyro_speed;
            estimator_.Start(imu_mux_.get(), kImuMount, [this](const ArmEstimator::Output& o) { OnEstimate(o); }); // EKF thread
        }
        if (!arm_on_) {
            std::cout << "RobotInterface started without the arm" << (imus_on_ ? " (IMU readings only)" : "")
                      << (base_on_ ? ", with the mobile base." : ".") << std::endl;
            return 0;
        }

		std::cout << "Waiting for IO thread to fetch initial encoder data..." << std::flush;
		std::this_thread::sleep_for(std::chrono::milliseconds(3000));

        // 5. WAIT FOR STATE TO POPULATE
        bool ready = false;
        for (int i = 0; i < 30; ++i) { // 30 tries * 100ms = 3 seconds
            if (is_initialized_.load()) {
                ready = true;
                std::cout << " Success!" << std::endl;
                break;
            }
            std::cout << "." << std::flush;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        // 6. IMU CALIBRATION SWEEP (moves the arm, ends at home, tares) or just the tare
        if (imus_on_) {
            if (ready) {
                if (opt.calibrate_imus) CalibrateImus();
                else TareImusFromEncoders();
            } else {
                std::cerr << "\nFailed to read initial encoders after 5 seconds. Falling back to zero tare." << std::endl;
                imu_mux_->imu_array[0].Tare();
                imu_mux_->imu_array[1].Tare();
            }
        }

        std::cout << "RobotInterface started:" << " arm" << (imus_on_ ? " + IMUs" : "") << (base_on_ ? " + mobile base" : "") << std::endl;
        return 0;
    }

    // Mobile base command, sent every 20 ms until changed: flags base::FORWARD / REVERSE / LEFT / RIGHT / BRAKE,
    // speed 0-100 % PWM (the cart is fast: keep it low). No effect if the base was not started.
    void SendBaseCommand(uint8_t flags, int speed_pct) { if (base_on_) base_.Set(flags, speed_pct); }
    // Sets the base pose back to the origin (x = y = heading = 0) while keeping the learned biases: restart the thread.
    void ResetBasePose() {
        if (!base_est_running_) return;
        base_est_running_ = false;
        if (base_est_thread_.joinable()) base_est_thread_.join();
        base_est_running_ = true;
        base_est_thread_ = std::thread(&RobotInterface::BaseEstimatorThread, this);
    }
    void BaseBrake() { if (base_on_) base_.Brake(); }
    // Gripper: 0 = closed .. 100 = open (sent by the IO thread at its next cycle, <= 50 ms)
    void SetGripper(int value, int speed = 50) { gripper_speed_ = speed; gripper_request_ = std::max(0, std::min(100, value)); }
    bool BaseConnected() const { return base_on_; }
    
    // Moves to all-zero joint angles at `speed` (default 30 as before; the lab rule for tests is <= 10), then tares.
	bool Home(int speed = 30) {
        if (!keep_running_) {
            std::cerr << "Robot is not running. Call Start() first." << std::endl;
            return false;
        }

        std::cout << "Sending robot to home position (0,0,0,0,0,0)..." << std::endl;
        mycobot::Angles zero_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        
        if (MoveAndWait(zero_angles, speed, speed >= 30 ? 15.0 : 45.0)) {
            std::cout << "Robot reached home. Taring IMUs." << std::endl;
            TareImusFromEncoders();
            return true;
        }
        std::cerr << "Timeout waiting for robot to reach home position." << std::endl;
        return false;
    }

    void Stop() {
        base_est_running_ = false;
        if (base_est_thread_.joinable()) base_est_thread_.join();
        if (base_on_) { base_.Stop(); base_on_ = false; }  // brakes first, then closes the link
        if (keep_running_) {
            keep_running_ = false;
            if (io_thread_.joinable()) io_thread_.join();
            estimator_.Stop();
        }
        
        if (imu_mux_) imu_mux_->Stop();
        
        if (arm_on_) {
            robot_.StopRobot();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            robot_.Disconnect();
            arm_on_ = false;
        }
    }

    void SendAngleCommand(const mycobot::Angles& target, int speed = 30) {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        command_queue_.push({target, speed});
    }

    RobotState GetState() {
        RobotState s;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            s = current_state_;
        }
        if (base_on_) {
            const base::Telemetry t = base_.Odometry();
            s.base_connected = t.valid && std::chrono::steady_clock::now() - t.received < std::chrono::milliseconds(300);
            for (int k = 0; k < 4; ++k) s.base_counts[k] = t.quad[k];
            s.base_pwm_left = t.pwm_left; s.base_pwm_right = t.pwm_right;
            s.base_status = t.status; s.base_packets = t.packets; s.base_lost = t.lost;
        }
        s.ee_world_pos = s.cartesian_pos;
        s.ee_world_orientation = s.cartesian_orientation;
        BaseOut b;
        { std::lock_guard<std::mutex> l(base_state_mutex_); b = base_out_; }
        if (b.valid) {
            s.base_state_valid = true;
            s.base_pos = Eigen::Vector3d(b.x, b.y, 0.0);
            s.base_orientation = Eigen::AngleAxisd(b.psi, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(b.pitch, Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(b.roll, Eigen::Vector3d::UnitX());
            s.base_heading_deg = b.psi * 180.0 / M_PI; s.base_roll_deg = b.roll * 180.0 / M_PI; s.base_pitch_deg = b.pitch * 180.0 / M_PI;
            s.base_speed = b.v;
            s.base_velocity = Eigen::Vector3d(b.v * std::cos(b.psi), b.v * std::sin(b.psi), 0.0);
            s.base_accel = b.a; s.base_yaw_rate_dps = b.r * 180.0 / M_PI;
            s.base_accel_bias = b.ba; s.base_gyro_bias_dps = b.bg * 180.0 / M_PI;
            s.base_still = b.still; s.base_wheel_speed = b.vw;
            // end effector in the world: base pose * forward kinematics (arm base origin taken as the base point)
            s.ee_world_pos = s.base_pos + s.base_orientation * s.cartesian_pos;
            s.ee_world_orientation = (s.base_orientation * s.cartesian_orientation).normalized();
        }
        return s;
    }
};

#endif
