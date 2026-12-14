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
#include "ArmKF.hpp"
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
    mycobot::Angles ukf_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // Kalman filter estimate (name kept for existing code)
    mycobot::Angles joint_velocities = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    
    std::array<double, 4> raw_imu_q2 = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 4> raw_imu_q5 = {1.0, 0.0, 0.0, 0.0};

    std::array<double, 5> imu_joint_angles{};                     // J1..J5 measured by the IMUs [deg]
    uint32_t imu_packet_ms = 0;                                   // ESP32 clock (ms since its boot) of that IMU packet
    // The move command being carried out (the filter does not use it; for logging and MoveAndWait)
    bool cmd_active = false;
    int cmd_speed = 0;
    mycobot::Angles cmd_target = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, 5> imu_offsets{};                          // learned IMU - encoder offset per joint [deg]
    std::array<bool, 5> imu_rejected{};      // this step the joint's IMU angle was too far off to use (filter gate)
    std::array<bool, 5> imu_disagrees{};     // rejected for 0.5 s straight: heading snap or IMU fault. Stays set
                                             // until the next tare (CalibrateImus / Home); nothing is re-tared
    std::array<bool, sensor::NUM_IMUS> imu_missing{};             // IMU not answering right now (last reading held)
    std::array<bool, sensor::NUM_IMUS> imu_needs_recalibration{}; // IMU was restarted: call CalibrateImus()

    Eigen::Vector3d cartesian_pos = Eigen::Vector3d::Zero(); 
    Eigen::Quaterniond cartesian_orientation = Eigen::Quaterniond::Identity(); 
};


// ============================================================================
// HARDWARE INTERFACE
// ============================================================================
class RobotInterface {
private:
    mycobot::MyCobotDirect robot_;
    std::unique_ptr<sensor::ImuMultiplexer> imu_mux_;
    ArmKF ukf_filter_; // linear Kalman filter (ArmKF.hpp); member name kept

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
    std::atomic<bool> reset_imu_offsets_{false};
    std::array<int, 5> imu_reject_count_{};      // consecutive gate rejections per joint (filter thread only)
    std::array<bool, 5> imu_disagrees_{};
    uint32_t imu_packet_ms_ = 0;                 // ESP32 time of the packet ImuJointAngles last read (filter thread only)
    uint32_t imu_last_used_ms_ = 0;              // ESP32 time of the last packet given to the filter
    // The IMU joint angles run ~20-50 ms behind the encoders even on the ESP32's own clock (BNO055 fusion +
    // reading). Measured 2026-12-10; 30 ms gave the best predictions offline.
    double imu_lag_s_ = 0.030;
    double gyro_lag_s_ = 0.015;   // BNO055 IMUPLUS gyro output delay (replay best 10-15 ms)

    // J1..J5 from the four IMUs. use[j] is false when one of joint j's two IMUs is missing (its last reading
    // is only being held). Returns false before the first tare.
    bool ImuJointAngles(std::array<double, 5>& deg, std::array<bool, 5>& use) {
        std::lock_guard<std::mutex> lock(imu_ref_mutex_);
        if (!imu_ref_set_) return false;
        imujoints::Quat al[sensor::NUM_IMUS];
        bool miss[sensor::NUM_IMUS];
        for (int k = 0; k < sensor::NUM_IMUS; ++k) {
            al[k] = imujoints::Aligned(imu_mux_->imu_array[k].GetNormalizedQuaternion(), imu_ref_[k], kImuMount[k]);
            miss[k] = imu_mux_->imu_array[k].IsMissing();
        }
        imu_packet_ms_ = imu_mux_->imu_array[0].GetTimestamp();  // all four slots come from the same packet
        deg = imujoints::JointsFromImus(al[2], al[0], al[3], al[1]);
        const bool base_arm = !miss[2] && !miss[0], arm_fore = !miss[0] && !miss[3], fore_wrist = !miss[3] && !miss[1];
        use = {base_arm, base_arm, arm_fore, fore_wrist, fore_wrist};
        return true;
    }

    // Dual Thread Variables
    std::thread io_thread_;
    std::thread imu_thread_;
    std::atomic<bool> keep_running_{false};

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
			bool valid = robot_.GetAngles(encoders); // we read first
			const auto read_time = std::chrono::steady_clock::now();
			if (valid) {
				std::lock_guard<std::mutex> lock(encoder_mutex_);
				latest_encoders_ = encoders;
				latest_encoders_time_ = read_time;
				new_encoder_data_ready_ = true;
			}
            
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

    // Fast Thread (100Hz): moves the Kalman filter forward, then applies new encoder / IMU readings
    void ImuUkfThread() {

		// make interval for 100hz loop:
        const auto interval = std::chrono::milliseconds(10);  // 100hz
        auto last_predict = std::chrono::steady_clock::now();
		// mark next time to run ( now );
		auto next_time = std::chrono::steady_clock::now();
		// auto last_time = std::chrono::steady_clock::now();

        while (keep_running_) {

			next_time += interval; // iterate next time

			// Computation
            if (imu_mux_) { // imu_mux_ is the pointer to the IMU multiplexer, which is running the thread loop getting readings from IMU
                bool has_new_enc = false;
                mycobot::Angles enc_copy;
                std::chrono::steady_clock::time_point enc_time;
                {
					// lock_guard so no one else can access encoder data while this block runs
                    std::lock_guard<std::mutex> lock(encoder_mutex_);
                    if (new_encoder_data_ready_) { // Has the encoder thread read new data?
                        enc_copy = latest_encoders_;
                        enc_time = latest_encoders_time_;
                        has_new_enc = true;
                        new_encoder_data_ready_ = false;
                    }
                }

                // if (has_new_enc && !is_initialized_) {
                //     ukf_filter_.InitState(enc_copy); // we populate the X vector with 6 angles from encoders
                //     // Immediately populate the state so Start() can read i	qt!
                //     {
                //         std::lock_guard<std::mutex> state_lock(state_mutex_);
                //         current_state_.raw_encoders = enc_copy;
                //     }
                //     is_initialized_ = true; // we have populated X and dont need to again
                //     last_time = std::chrono::steady_clock::now();
                //     continue; 
                // }

                if (is_initialized_) { // Base case, everything is setup, see next case for setup
                    mycobot::Angles local_target;
                    int local_speed = 0;
                    bool is_active = active_command_; // we access the atmoic bool from encoder thread, true if command sent
                    

                    // Command bookkeeping only (MoveAndWait waits for active_command_ to clear). The filter does
                    // not use the command: the speed comes from the readings.
                    if (is_active) {
                        {
                            std::lock_guard<std::mutex> target_lock(target_state_mutex_);
                            local_target = target_angles_;
                            local_speed = target_speed_;
                        }
                        const mycobot::Angles current = ukf_filter_.GetFilteredAngles();
                        double max_err = 0.0;
                        for (int i = 0; i < 6; i++) max_err = std::max(max_err, std::abs(local_target[i] - current[i]));
                        if (max_err <= 1.0) active_command_ = false;
                    }

					// Read quaterions
                    std::array<double, 4> q_imu2 = imu_mux_->imu_array[0].GetAlignedQuaternion();
                    std::array<double, 4> q_imu5 = imu_mux_->imu_array[1].GetAlignedQuaternion();

                    if (reset_imu_offsets_.exchange(false)) { // after a new tare
                        ukf_filter_.ResetImuOffsets();
                        imu_reject_count_.fill(0);
                        imu_disagrees_.fill(false);
                    }
                    const auto now = std::chrono::steady_clock::now();
                    ukf_filter_.Predict(std::chrono::duration<double>(now - last_predict).count()); // constant speed
                    last_predict = now;
                    if (has_new_enc) {   // applied for the moment GetAngles returned them
                        ukf_filter_.UpdateEncoders(enc_copy, std::chrono::duration<double>(now - enc_time).count());
                    }
                    std::array<double, 5> imu_deg{};
                    std::array<bool, 5> imu_use{};
                    std::array<bool, 5> imu_rej{};
                    bool imu_used = false;
                    if (ImuJointAngles(imu_deg, imu_use) && imu_packet_ms_ != imu_last_used_ms_) { // each packet once
                        imu_last_used_ms_ = imu_packet_ms_;
                        const double now_s = std::chrono::duration<double>(now.time_since_epoch()).count();
                        const double taken = imu_mux_->PacketTime(imu_packet_ms_) - imu_lag_s_;
                        imu_rej = ukf_filter_.UpdateImuAngles(imu_deg, imu_use, std::max(0.0, now_s - taken));
                        imu_used = true;
                        if (use_gyro_speed) {  // gyro joint speeds as a direct speed measurement (same packet)
                            const mycobot::Angles fa = ukf_filter_.GetFilteredAngles();
                            const double e[6] = {fa[0], fa[1], fa[2], fa[3], fa[4], fa[5]};
                            auto g = [&](int k) { auto v = imu_mux_->imu_array[k].GetGyro(); return imujoints::Vec3{v[0], v[1], v[2]}; };
                            const auto rate = imujoints::JointRatesFromGyros(e, kImuMount[2], kImuMount[0], kImuMount[3], kImuMount[1],
                                                                              g(2), g(0), g(3), g(1));
                            const double gtaken = imu_mux_->PacketTime(imu_packet_ms_) - gyro_lag_s_;
                            ukf_filter_.UpdateGyroRates(rate, imu_use, std::max(0.0, now_s - gtaken));
                        }
                    }
                    for (int j = 0; imu_used && j < 5; ++j) {
                        imu_reject_count_[j] = imu_rej[j] ? imu_reject_count_[j] + 1 : 0;
                        if (imu_reject_count_[j] == 25 && !imu_disagrees_[j]) { // 0.5 s of 50 Hz packets
                            imu_disagrees_[j] = true;
                            std::cerr << "IMU WARNING: J" << j + 1 << " IMU angle disagrees with the encoder by more than "
                                      << ukf_filter_.gate_deg << " deg (heading snap or IMU fault). It is not being used. "
                                      << "Call CalibrateImus() when the arm can move safely." << std::endl;
                        }
                    }
                    
                    mycobot::Angles filtered_angles = ukf_filter_.GetFilteredAngles();
                    mycobot::Angles filtered_vels = ukf_filter_.GetFilteredVelocities();
                    
                    Eigen::Matrix<double, 6, 1> filtered_deg_vec;
                    for (int i = 0; i < 6; i++) {
                        filtered_deg_vec(i) = filtered_angles[i];
                    }

                    Eigen::Matrix4d fk_matrix = ForwardKinematics(filtered_deg_vec);
                    Eigen::Vector3d pos = fk_matrix.block<3, 1>(0, 3);
                    Eigen::Quaterniond rot(fk_matrix.block<3, 3>(0, 0));
                    rot.normalize();

                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (has_new_enc) current_state_.raw_encoders = enc_copy;
                    current_state_.ukf_angles = filtered_angles;
                    current_state_.joint_velocities = filtered_vels;
                    current_state_.cmd_active = is_active;
                    current_state_.cmd_speed = local_speed;
                    if (is_active) current_state_.cmd_target = local_target;
                    current_state_.raw_imu_q2 = q_imu2;
                    current_state_.raw_imu_q5 = q_imu5;
                    current_state_.imu_joint_angles = imu_deg;
                    current_state_.imu_packet_ms = imu_packet_ms_;
                    current_state_.imu_offsets = ukf_filter_.GetImuOffsets();
                    current_state_.imu_rejected = imu_rej;
                    current_state_.imu_disagrees = imu_disagrees_;
                    for (int k = 0; k < sensor::NUM_IMUS; ++k) {
                        current_state_.imu_missing[k] = imu_mux_->imu_array[k].IsMissing();
                        current_state_.imu_needs_recalibration[k] = imu_mux_->imu_array[k].NeedsRecalibration();
                    }
                    current_state_.cartesian_pos = pos;
                    current_state_.cartesian_orientation = rot;
                } else if (has_new_enc) {
                    ukf_filter_.InitState(enc_copy); // we populate the X vector with 6 angles from encoders
                    // Immediately populate the state so Start() can read i	qt!
                    {
                        std::lock_guard<std::mutex> state_lock(state_mutex_);
                        current_state_.raw_encoders = enc_copy;
                    }
                    is_initialized_ = true; // we have populated X and dont need to again
                    // last_time = std::chrono::steady_clock::now();
                    // continue; 
				};
            }

			// sleep until next time
			auto sleep_time = next_time - std::chrono::milliseconds(1);
			if (std::chrono::steady_clock::now() < sleep_time) {
				std::this_thread::sleep_until(sleep_time);
			}
            // auto elapsed = std::chrono::steady_clock::now() - now;
            // if (elapsed < interval) {
            //     std::this_thread::sleep_for(interval - elapsed);
            // }
			while (std::chrono::steady_clock::now() < next_time) {}
        }
    }

    // Sends one move through the command queue and waits until every encoder is within 1.5 deg
    // of the target and the command is finished. Returns false on timeout.
    // Needed because SendAngleCommand() only queues the move: the IO thread sends the next queued
    // command every loop (50 ms) without waiting for the previous move to finish.
    bool MoveAndWait(const mycobot::Angles& target, int speed, double timeout_s) {
        SendAngleCommand(target, speed); // thread-safe queue instead of direct serial writes
        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start_time < std::chrono::duration<double>(timeout_s)) {
            RobotState state = GetState();
            bool there = true;
            for (int i = 0; i < 6; ++i) {
                if (std::abs(state.raw_encoders[i] - target[i]) > 1.5) { // 1.5 degree tolerance
                    there = false;
                    break;
                }
            }
            if (there && !active_command_) return true;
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
        }
        reset_imu_offsets_ = true;
        std::cout << "Dynamically tared IMUs to current encoder positions." << std::endl;
    }

    int Start(bool calibrate_imus = true) {
        RobotPorts ports = autoDiscoverDevices(); // Dont know if this should be it's own header
        if (ports.arm_port.empty() || ports.imu_port.empty()) {
            std::cerr << "Failed to discover necessary ports." << std::endl;
            return 1;
        }

        imu_mux_ = std::make_unique<sensor::ImuMultiplexer>(ports.imu_port, B500000); // we make a pointer on the heap for our IMU class
        imu_mux_->Start(); // starts the IMU thread loop serial read
        std::this_thread::sleep_for(std::chrono::milliseconds(500)); // Wait IMU thread to spin up properly
        
        imu_mux_->imu_array[0].SetMountingRotation(0.0, 1.0, 0.0, 0.0); // 180 degree rotation about x axis
        // Wrist IMU (replaced 2026-12-01). Measured with joint moves: at home the sensor's
        // x points backward (-X base), y points up (+Z base), z points left (+Y base),
        // i.e. 180 deg about the (0,1,1)/sqrt2 axis. The old wrist IMU was (0.7071, -0.7071, 0, 0).
        imu_mux_->imu_array[1].SetMountingRotation(0.0, 0.0, 0.7071, 0.7071);

        if (!robot_.Connect(ports.arm_port, B1000000)) { // We connect through our MyCobotDirect api which mimcs allows us to set our own serial port
            std::cerr << "Failed to connect to MyCobot on port " << ports.arm_port << std::endl;
            return 1;
        }
        robot_.PowerOn(); 

        std::this_thread::sleep_for(std::chrono::milliseconds(1000)); // wait for arm to boot up

        // We start the background threads after the robot is connected and IMUs are initialized
        if (!keep_running_) {
            keep_running_ = true;
            io_thread_ = std::thread(&RobotInterface::EncoderCommandThread, this); // We start the arm thread
            imu_thread_ = std::thread(&RobotInterface::ImuUkfThread, this); // we start the Unscented Kalman Filter thread
        }

		std::cout << "Waiting for IO thread to fetch initial encoder data..." << std::flush;
		std::this_thread::sleep_for(std::chrono::milliseconds(3000));

        // 2. WAIT FOR STATE TO POPULATE
        bool ready = false;
        RobotState initial_state;


		// while (!is_initialized_.load()) {
        //     std::cout << "." << std::flush;
        //     std::this_thread::sleep_for(std::chrono::milliseconds(500)); 
        // }

        for(int i = 0; i < 30; ++i) { // 30 tries * 100ms = 3 seconds
            if (is_initialized_.load()) {
                initial_state = GetState();
                ready = true;
                std::cout << " Success!" << std::endl;
                break;
            }
            std::cout << "." << std::flush;
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Fixed from 1000ms
        }
        //for(int i = 0; i < 50; ++i) { // Give it up to 5 seconds
            // is_initialized_ is set to true by ImuUkfThread once it gets the first encoders
            //if (is_initialized_.load()) {
        //std::cout << "waiting" << std::endl;
        //while (!is_initialized_.load()) {
        //    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        //    std::cout << "." << std::flush;
        //}
        //initial_state = GetState();
        //ready = true;
          //      std::cout << " Success!" << std::endl;
                //break;
            //}
           // std::cout << "." << std::flush;
            //std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        //}

        // 3. IMU CALIBRATION SWEEP (moves the arm, ends at home, tares) or just the tare
        if (ready) {
            if (calibrate_imus) CalibrateImus();
            else TareImusFromEncoders();
        } else {
            std::cerr << "\nFailed to read initial encoders after 5 seconds. Falling back to zero tare." << std::endl;
            imu_mux_->imu_array[0].Tare();
            imu_mux_->imu_array[1].Tare();
        }

        std::cout << "RobotInterface successfully started dual-thread execution." << std::endl;
        return 0;
    }
    
	void Home() {
        if (!keep_running_) {
            std::cerr << "Robot is not running. Call Start() first." << std::endl;
            return;
        }

        std::cout << "Sending robot to home position (0,0,0,0,0,0)..." << std::endl;
        mycobot::Angles zero_angles = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        
        if (MoveAndWait(zero_angles, 30, 15.0)) {
            std::cout << "Robot reached home. Taring IMUs." << std::endl;
            TareImusFromEncoders();
        } else {
            std::cerr << "Timeout waiting for robot to reach home position." << std::endl;
        }
    }

    void Stop() {
        if (keep_running_) {
            keep_running_ = false;
            if (io_thread_.joinable()) io_thread_.join();
            if (imu_thread_.joinable()) imu_thread_.join();
        }
        
        if (imu_mux_) imu_mux_->Stop();
        
        robot_.StopRobot();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        robot_.Disconnect();
    }

    void SendAngleCommand(const mycobot::Angles& target, int speed = 30) {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        command_queue_.push({target, speed});
    }

    RobotState GetState() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return current_state_;
    }
};

#endif
