// ArmEstimator.hpp : the arm's joint state from the encoders + the 4 IMUs, in its own 100 Hz thread.
// Chosen 2026-12-14 (users/test/data/filter_comparison_20261214): EKF (FkQuatFilter.hpp) + gyro joint speeds.
//
// RobotInterface::Start() starts it, Stop() stops it. The IO thread hands it every encoder reading
// (PushEncoders); it reads the IMU packets itself. After every step it calls the callback RobotInterface gave
// it, and RobotInterface writes the result into its RobotState (GetState()).
//
// State x (21):  theta1..6 link angles [deg] | omega1..6 [deg/s] | psi arm, fore, wrist: IMU heading drift [deg]
//                b2..b4 backlash width [deg] | c arm, fore, wrist: IMU tilt error about the J2-J4 axis [deg]
// Every 10 ms:
//   PREDICT    theta += omega*dt                     P = F P F^T + Q dt   (constant speed, q_acc)
//   ENCODERS   z_j = theta_j - age*omega_j - s_j*b_j/2 + v,  R = 0.143 deg^2  (20 Hz; s_j = last direction of J2..J4)
//   IMUS       y_k = Log(q_meas,k * q_pred,k^-1)  [deg], 3 per IMU, R = 3 deg^2 per axis  (50 Hz, ~31 ms old)
//              q_meas,k = base^-1 * imu_k (both tared),  q_pred,k = Rz(psi_k) * FK_k(theta - age*omega, theta2 + c_k)
//              rejected when |y| > max(5 deg, 3 sigma)
//   GYROS      z_j = a_j . (w_child - w_parent),  R = 0.3 + (1000 * age)^2  (same packet, ~15 ms old)
// Output: theta (link angles: what the arm really is, for forward kinematics) and theta - s*b/2 (motor side:
// what the encoders should read).
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <mutex>
#include <thread>
#include "MyCobotDirect.hpp"
#include "ImuSensor.hpp"
#include "ImuJoints.hpp"
#include "FkQuatFilter.hpp"

class ArmEstimator {
public:
    // IMU slots on the ESP32: 0 ARM (link 2), 1 WRIST (link 5), 2 BASE, 3 FOREARM (link 3).
    // Filter IMU index k: 0 arm, 1 forearm, 2 wrist (each measured relative to the base IMU).
    static constexpr int kSlotOf[3] = {0, 3, 1};
    static constexpr const char* kImuName[3] = {"ARM", "FOREARM", "WRIST"};

    struct Output {
        bool valid = false;                     // false until the first encoder reading
        double t = 0.0;                         // steady_clock time of this step [s]
        mycobot::Angles link_deg{};             // theta: link angles (IMU-corrected) -> forward kinematics
        mycobot::Angles motor_deg{};            // theta - s*b/2: what the encoders should read
        mycobot::Angles speed_dps{};            // omega
        std::array<double, 3> heading_drift{};  // psi: IMU heading drift, arm / forearm / wrist [deg]
        std::array<double, 3> tilt_error{};     // c: IMU tilt error about the J2-J4 axis, arm / forearm / wrist [deg]
        std::array<double, 3> backlash{};       // b2..b4: backlash width [deg]
        std::array<double, 3> direction{};      // s2..s4: last direction of J2..J4 (+1 / -1, 0 = not moved yet)
        mycobot::Angles encoders{};             // last encoder reading given to the filter
        bool new_encoders = false;              // that reading arrived in this step
        double enc_age = 0.0, imu_age = 0.0;    // [s] how old the last encoder / IMU reading was when applied
        bool imu_step = false;                  // a new IMU packet was applied in this step
        uint32_t imu_packet_ms = 0;             // ESP32 time of the last applied packet
        std::array<double, 5> imu_joint_deg{};  // J1..J5 from the IMUs alone (JointsFromImus; display only)
        std::array<double, 5> gyro_dps{};       // J1..J5 speeds from the gyros (what UpdateGyroRates got)
        bool gyro_used = false;
        std::array<bool, 3> imu_rejected{};     // this packet's IMU orientation failed the gate
        std::array<bool, 3> imu_disagrees{};    // failed it for reject_warn packets straight (stays until a tare)
    };
    using Callback = std::function<void(const Output&)>;

    // settings (set before Start)
    bool use_gyro = true;
    double imu_lag_s = 0.031;   // BNO055 fusion + ESP32 reading: the quaternions are this old at packet time
    double gyro_lag_s = 0.015;  // gyro output delay (replay best 10-15 ms)
    double enc_lag_s = 0.0;     // servo staleness on top of the read time (0 until measured against a non-encoder reference)
    int reject_warn = 25;       // 0.5 s of 50 Hz packets

    ~ArmEstimator() { Stop(); }

    void Start(sensor::ImuMultiplexer* mux, const imujoints::Quat mount[sensor::NUM_IMUS], Callback cb) {
        if (running_) return;
        mux_ = mux;
        for (int k = 0; k < sensor::NUM_IMUS; ++k) mount_[k] = mount[k];
        cb_ = std::move(cb);
        running_ = true;
        thread_ = std::thread(&ArmEstimator::Loop, this);
    }
    void Stop() {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }
    // IO thread: every encoder reading, with the time GetAngles returned it.
    void PushEncoders(const mycobot::Angles& deg, std::chrono::steady_clock::time_point t) {
        std::lock_guard<std::mutex> lock(in_mutex_);
        enc_ = deg;
        enc_time_ = t;
        enc_new_ = true;
    }
    // After a tare: the raw quaternion of each IMU at that moment (RefForTare). Until the first call the filter
    // runs on the encoders alone. Heading drift and tilt error restart from 0; backlash is kept.
    void SetReferences(const std::array<imujoints::Quat, sensor::NUM_IMUS>& ref) {
        std::lock_guard<std::mutex> lock(in_mutex_);
        ref_ = ref;
        ref_set_ = true;
        reset_ = true;
    }
    fkq::FKFilter& Filter() { return ekf_; }  // tuning before Start (not thread-safe afterwards)
    void SetMount(const imujoints::Quat mount[sensor::NUM_IMUS]) {  // replay tests (Start() sets it otherwise)
        for (int k = 0; k < sensor::NUM_IMUS; ++k) mount_[k] = mount[k];
    }

private:
    fkq::FKFilter ekf_;
    sensor::ImuMultiplexer* mux_ = nullptr;
    imujoints::Quat mount_[sensor::NUM_IMUS];
    Callback cb_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    // Step() runs on the estimator thread only (or the replay test's thread)

    std::mutex in_mutex_;  // encoders and references from other threads
    mycobot::Angles enc_{};
    std::chrono::steady_clock::time_point enc_time_{};
    bool enc_new_ = false;
    std::array<imujoints::Quat, sensor::NUM_IMUS> ref_{};
    bool ref_set_ = false, reset_ = false;

    // filter thread only
    uint32_t last_pkt_ = 0;
    std::array<int, 3> reject_count_{};
    Output out_;

    static double Sec(std::chrono::steady_clock::time_point t) {
        return std::chrono::duration<double>(t.time_since_epoch()).count();
    }

public:
    // One IMU packet: raw quaternions and gyros of the 4 slots, all from the same ESP32 packet.
    struct Packet {
        uint32_t esp_ms = 0;                      // ESP32 clock of the packet
        double taken = 0.0;                       // the same moment on the steady_clock [s] (ImuMultiplexer::PacketTime)
        imujoints::Quat raw[sensor::NUM_IMUS];    // GetNormalizedQuaternion
        imujoints::Vec3 gyro[sensor::NUM_IMUS];   // GetGyro [deg/s], sensor frame
        bool missing[sensor::NUM_IMUS] = {false, false, false, false};
    };
    // One filter step at time now_s [s]: predict by dt, then the encoder reading (if any, `enc_age` s old),
    // then the IMU packet (if any). The thread calls this every 10 ms; the replay tests call it on logged data.
    // The first call must carry encoders (the state starts there).
    const Output& Step(double now_s, double dt, const mycobot::Angles* enc, double enc_age, const Packet* pkt) {
        bool reset;
        std::array<imujoints::Quat, sensor::NUM_IMUS> ref;
        bool have_ref;
        {
            std::lock_guard<std::mutex> lock(in_mutex_);
            have_ref = ref_set_; ref = ref_; reset = reset_; reset_ = false;
        }
        if (!init_) {
            if (!enc) return out_;
            ekf_.Init(enc->data());
            init_ = true;
            dt = 0.0;
        }
        if (reset) {
            ekf_.ResetDrift();
            reject_count_.fill(0);
            out_.imu_disagrees.fill(false);
        }

        // PREDICT: theta += omega*dt
        ekf_.Predict(dt);

        // ENCODERS (20 Hz): z = theta - age*omega - s*b/2
        out_.new_encoders = enc != nullptr;
        if (enc) {
            out_.encoders = *enc;
            out_.enc_age = enc_age + enc_lag_s;
            ekf_.UpdateEncoders(enc->data(), out_.enc_age);
        }

        // IMU PACKET (50 Hz): orientations, then gyro speeds from the same packet
        out_.imu_step = false;
        out_.imu_rejected.fill(false);
        if (pkt && have_ref) ImuStep(ref, *pkt, now_s);
        Publish(now_s);
        return out_;
    }

private:
    bool init_ = false;

    void Loop() {
        using clock = std::chrono::steady_clock;
        const auto interval = std::chrono::milliseconds(10);  // 100 Hz
        auto next = clock::now(), last = next;
        Packet pk;
        while (running_) {
            next += interval;
            std::this_thread::sleep_until(next);
            const auto now = clock::now();
            if (now - next > 5 * interval) next = now;  // fell far behind (system busy): don't catch up in a burst

            mycobot::Angles enc;
            clock::time_point enc_t;
            bool new_enc;
            {
                std::lock_guard<std::mutex> lock(in_mutex_);
                enc = enc_; enc_t = enc_time_; new_enc = enc_new_; enc_new_ = false;
            }
            // a new IMU packet? (all slots share the packet time)
            const uint32_t esp = mux_ ? mux_->imu_array[0].GetTimestamp() : 0;
            const bool new_pkt = esp != 0 && esp != last_pkt_;
            if (new_pkt) {
                last_pkt_ = esp;
                pk.esp_ms = esp;
                pk.taken = mux_->PacketTime(esp);
                for (int s = 0; s < sensor::NUM_IMUS; ++s) {
                    pk.raw[s] = mux_->imu_array[s].GetNormalizedQuaternion();
                    const auto v = mux_->imu_array[s].GetGyro();
                    pk.gyro[s] = {v[0], v[1], v[2]};
                    pk.missing[s] = mux_->imu_array[s].IsMissing();  // not answering: last reading only held
                }
            }
            if (!init_ && !new_enc) { last = now; continue; }
            Step(Sec(now), std::chrono::duration<double>(now - last).count(), new_enc ? &enc : nullptr,
                 std::chrono::duration<double>(now - enc_t).count(), new_pkt ? &pk : nullptr);
            last = now;
        }
    }

    void ImuStep(const std::array<imujoints::Quat, sensor::NUM_IMUS>& ref, const Packet& pk, double now_s) {
        using namespace imujoints;
        Quat al[sensor::NUM_IMUS];
        const bool* miss = pk.missing;
        for (int s = 0; s < sensor::NUM_IMUS; ++s) al[s] = Aligned(pk.raw[s], ref[s], mount_[s]);  // tared, base frame
        const Vec3* g = pk.gyro;
        out_.imu_step = true;
        out_.imu_packet_ms = pk.esp_ms;
        out_.imu_age = std::max(0.0, now_s - (pk.taken - imu_lag_s));
        out_.imu_joint_deg = JointsFromImus(al[2], al[0], al[3], al[1]);

        // ORIENTATIONS: each IMU relative to the base IMU, compared with forward kinematics
        const Quat qb = Conj(al[2]);
        for (int k = 0; k < 3; ++k) {
            const int s = kSlotOf[k];
            if (miss[2] || miss[s]) continue;
            const bool ok = ekf_.UpdateImu(k, Mul(qb, al[s]), out_.imu_age);
            out_.imu_rejected[k] = !ok;
            reject_count_[k] = ok ? 0 : reject_count_[k] + 1;
            if (reject_count_[k] == reject_warn && !out_.imu_disagrees[k]) {
                out_.imu_disagrees[k] = true;
                std::cerr << "IMU WARNING: the " << kImuName[k] << " IMU disagrees with forward kinematics by more than "
                          << ekf_.gate_deg << " deg for " << reject_warn << " packets (heading snap or IMU fault). "
                          << "It is not being used until the next tare (CalibrateImus() / Home())." << std::endl;
            }
        }

        // GYROS: joint speeds from the angular rates of the two IMUs around each joint
        out_.gyro_used = false;
        if (use_gyro) {
            double th[6];
            for (int j = 0; j < 6; ++j) th[j] = ekf_.x(j);
            out_.gyro_dps = JointRatesFromGyros(th, mount_[2], mount_[0], mount_[3], mount_[1], g[2], g[0], g[3], g[1]);
            const bool base_arm = !miss[2] && !miss[0], arm_fore = !miss[0] && !miss[3], fore_wrist = !miss[3] && !miss[1];
            const std::array<bool, 5> use = {base_arm, base_arm, arm_fore, fore_wrist, fore_wrist};
            ekf_.UpdateGyroRates(out_.gyro_dps, use, std::max(0.0, now_s - (pk.taken - gyro_lag_s)));
            out_.gyro_used = true;
        }
    }

    void Publish(double now_s) {
        out_.valid = true;
        out_.t = now_s;
        for (int j = 0; j < 6; ++j) {
            out_.link_deg[j] = ekf_.x(j);
            out_.motor_deg[j] = ekf_.Motor(j);
            out_.speed_dps[j] = ekf_.x(6 + j);
        }
        for (int k = 0; k < 3; ++k) {
            out_.heading_drift[k] = ekf_.x(12 + k);
            out_.backlash[k] = ekf_.x(15 + k);
            out_.tilt_error[k] = ekf_.x(18 + k);
            out_.direction[k] = ekf_.s[k];
        }
        if (cb_) cb_(out_);
    }
};
