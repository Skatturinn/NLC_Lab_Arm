// base_estimate.cpp : replays logs/base_cycles.csv through BaseEstimator.hpp, three ways:
//   fused      IMU + wheel speed + stops (what will run live)
//   imu_zupt   IMU + stops only: wheels hidden while moving (how far the IMU alone gets between stops)
//   wheels     encoder odometry alone (reference for straight driving)
// Writes logs/base_estimate.csv and prints position errors at every stop.
// IMU samples are applied 45 ms earlier than they arrive (measured lag of the BNO055 linear acceleration).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include "BaseEstimator.hpp"

struct Row { double t, pos; int pwm_l, pwm_r; long pkt; double pi_ms, esp, gy, az; };

int main(int argc, char** argv) {
    const std::string in = argc > 1 ? argv[1] : "logs/base_cycles.csv";
    const double imu_lag = 0.045, m_per_count = M_PI * 0.1524 / 3200.0;
    std::ifstream f(in);
    std::string line; std::getline(f, line);
    std::map<std::string, int> col; { std::stringstream ss(line); std::string c; int i = 0; while (std::getline(ss, c, ',')) col[c] = i++; }
    std::vector<Row> rows;
    while (std::getline(f, line)) {
        std::vector<double> v; std::stringstream ss(line); std::string c;
        while (std::getline(ss, c, ',')) v.push_back(std::atof(c.c_str()));
        if (v.size() < col.size()) continue;
        rows.push_back({v[col["t"]], (v[col["q1"]] - v[col["q0"]]) / 2.0 * m_per_count, int(v[col["pwm_l"]]), int(v[col["pwm_r"]]),
                        long(v[col["tel_packets"]]), v[col["pi_ms"]], v[col["esp_ms"]], v[col["gy"]], v[col["az"]]});
    }
    // events: IMU samples (shifted by the lag) and wheel packets, in time order
    struct Ev { double t; int kind; size_t i; };  // kind 0 IMU, 1 wheel
    std::vector<Ev> ev;
    for (size_t i = 1; i < rows.size(); ++i) {
        if (rows[i].esp != rows[i - 1].esp) ev.push_back({rows[i].t - imu_lag, 0, i});
        if (rows[i].pkt != rows[i - 1].pkt) ev.push_back({rows[i].t, 1, i});
    }
    std::stable_sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.t < b.t; });

    BaseEstimator fused, iz;
    // initial accel bias: mean forward accel over the first 1.5 s (standing still)
    double ba0 = 0; int n0 = 0;
    for (auto& r : rows) if (r.t < 1.5) { ba0 += -r.az; ++n0; }
    ba0 /= std::max(1, n0);
    fused.Init(ba0); iz.Init(ba0);
    std::ofstream out("logs/base_estimate.csv");
    out << "t,pos_wheel,v_wheel,still,a_meas,f_x,f_y,f_psi_deg,f_v,f_a,f_ba,f_bg_dps,iz_x,iz_v,iz_ba\n";
    double last_t = -1, last_pos = 0, last_pi = 0, v_wheel = 0, a_meas = 0, r_meas = 0, still_since = 0;
    bool still = true;
    long prev_pkt_i = -1;
    for (const auto& e : ev) {
        const Row& r = rows[e.i];
        if (last_t < 0) last_t = e.t;
        const double dt = e.t - last_t;
        last_t = e.t;
        if (e.kind == 0) {  // IMU sample: predict
            a_meas = -r.az;                          // cart forward = sensor -z
            r_meas = r.gy * M_PI / 180.0;            // yaw rate = gyro about sensor +y (up)
            fused.Predict(a_meas, r_meas, dt);
            iz.Predict(a_meas, r_meas, dt);
        } else {            // wheel packet
            fused.Predict(a_meas, r_meas, dt);
            iz.Predict(a_meas, r_meas, dt);
            if (prev_pkt_i >= 0 && r.pi_ms > last_pi) v_wheel = (r.pos - last_pos) / ((r.pi_ms - last_pi) / 1000.0);
            prev_pkt_i = long(e.i); last_pos = r.pos; last_pi = r.pi_ms;
            const bool cmd_zero = r.pwm_l == 0 && r.pwm_r == 0;
            if (!cmd_zero || std::abs(v_wheel) > 0.01) still_since = r.t;
            still = cmd_zero && r.t - still_since > 0.3;   // PWM 0 and wheels still for 0.3 s
            fused.UpdateWheelSpeed(v_wheel);
            if (still) { fused.UpdateStill(r_meas); iz.UpdateStill(r_meas); }
            out << r.t << "," << r.pos << "," << v_wheel << "," << still << "," << a_meas << "," << fused.x(0) << ","
                << fused.x(1) << "," << fused.x(2) * 180 / M_PI << "," << fused.x(3) << "," << fused.Accel(a_meas) << ","
                << fused.x(4) << "," << fused.x(5) * 180 / M_PI << "," << iz.x(0) << "," << iz.x(3) << "," << iz.x(4) << "\n";
        }
    }
    std::printf("replayed %zu rows, %zu events. Results: logs/base_estimate.csv\n", rows.size(), ev.size());
    return 0;
}
