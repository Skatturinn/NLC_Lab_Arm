// eval_weights.cpp LOG.csv : IMU joint accuracy vs encoders, then ArmKF over the log for several weightings.
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include "ImuJoints.hpp"
#include "ArmKF.hpp"
using namespace imujoints;
struct Row { double t; std::array<double,6> e; Quat q[4]; int cal[4]; int pass; };
int main(int, char** argv) {
    std::ifstream in(argv[1]); std::string line; std::getline(in, line);
    std::vector<Row> R;
    while (std::getline(in, line)) {
        std::stringstream ss(line); std::string f; std::vector<double> v;
        while (std::getline(ss, f, ',')) v.push_back(std::stod(f));
        Row r; r.t = v[0]; for (int i=0;i<6;i++) r.e[i]=v[1+i];
        for (int k=0;k<4;k++){ for(int i=0;i<4;i++) r.q[k][i]=v[7+5*k+i]; r.cal[k]=int(v[11+5*k]); }
        r.pass = int(v[27]); R.push_back(r);
    }
    const Quat M[4] = {{0,1,0,0}, {0,0,0.70710678,0.70710678}, {0.5,0.5,-0.5,-0.5}, {0.5,0.5,-0.5,0.5}};
    size_t i0 = 0; while (i0 < R.size() && R[i0].pass == 0) i0++;
    size_t tare = i0 - 100;  // 1 s before the first move, arm still
    auto links = [&](const double* e){ return std::array<Quat,4>{LinkArm(e), LinkWrist(e), Quat{1,0,0,0}, LinkForearm(e)}; };
    auto L0 = links(R[tare].e.data()); Quat ref[4];
    for (int k=0;k<4;k++) ref[k] = RefForTare(R[tare].q[k], M[k], L0[k]);
    std::vector<std::array<double,5>> J(R.size()); std::vector<bool> ok(R.size());
    int zeros = 0;
    std::array<double,5> last{};
    for (size_t i=0;i<R.size();i++) {
        bool valid = true; for (int k=0;k<4;k++) if (Norm(R[i].q[k]) < 0.5) valid = false;
        if (!valid) { zeros++; J[i] = last; ok[i] = false; continue; }
        Quat al[4]; for (int k=0;k<4;k++) al[k] = Aligned(R[i].q[k], ref[k], M[k]);
        J[i] = JointsFromImus(al[2], al[0], al[3], al[1]); last = J[i]; ok[i] = true;
    }
    // still = encoders unchanged for the surrounding 1 s
    std::vector<bool> still(R.size(), false);
    for (size_t i=50;i+50<R.size();i++){ bool s=true; for(size_t k=i-50;k<=i+50&&s;k++) for(int j=0;j<5;j++) if (std::fabs(R[k].e[j]-R[i].e[j])>0.15) {s=false;break;} still[i]=s; }
    std::cout << R.size() << " rows (" << std::fixed << std::setprecision(1) << R.back().t - R.front().t << " s), zero IMU packets " << zeros << ", tare at t=" << R[tare].t << " s\n\n";
    std::cout << "IMU joint angle - encoder [deg]      J1     J2     J3     J4     J5\n";
    double var_static[5];
    for (int mode=0; mode<3; mode++) {
        const char* name[3] = {"arm still:   mean (bias)", "arm still:   std        ", "arm moving:  rms        "};
        std::cout << "  " << name[mode] << "          ";
        for (int j=0;j<5;j++) {
            double s=0,s2=0; int n=0;
            for (size_t i=i0;i<R.size();i++) { if (!ok[i]) continue; if ((mode<2) != bool(still[i])) continue; double d=std::remainder(J[i][j]-R[i].e[j],360.0); s+=d; s2+=d*d; n++; }
            double m=s/n, sd=std::sqrt(std::max(0.0,s2/n-m*m)), rms=std::sqrt(s2/n);
            if (mode==1) var_static[j]=s2/n;
            std::cout << std::setw(7) << std::setprecision(2) << (mode==0? m : mode==1? sd : rms);
        }
        std::cout << "\n";
    }
    // delay: shift IMU angle in time to best match encoders (moving rows)
    std::cout << "  encoder delay behind IMU [ms]        ";
    for (int j=0;j<5;j++){ double best=1e18; int bs=0; for (int s=-10;s<=30;s++){ double e2=0; int n=0; for(size_t i=i0+40;i+40<R.size();i++){ if(still[i]||!ok[i]) continue; double d=std::remainder(J[i-s][j]-R[i].e[j],360.0); e2+=d*d; n++; } if(e2/n<best){best=e2/n;bs=s;} } std::cout << std::setw(7) << bs*10; }
    std::cout << "\n\n";
    double rimu = 0; for (int j=0;j<5;j++) rimu += var_static[j]; rimu /= 5;
    std::cout << "Measured IMU variance with the arm still (avg J1..J5): " << std::setprecision(2) << rimu << " deg^2\n\n";
    std::cout << "Filter over the log (encoders at 20 Hz, IMUs at 100 Hz, zero packets skipped):\n";
    std::cout << "   r_enc   r_imu  IMU weight  offset-drift | still: |est-enc| mean  max | moving: est vs next encoder rms   (encoders only 5 Hz)\n";
    struct C { double re, ri, qb = 0.0; };
    std::vector<C> cases = {{0.01,0.05},{0.01,1e9},{0.01,rimu},{0.1,rimu},{0.25,rimu},{1.0,rimu},{0.01,rimu,1e-5},{0.01,rimu,1e-4},{0.01,rimu,3e-4},{0.01,rimu,1e-3},{0.01,rimu,1e-2},{0.01,0.05,1e-4},{0.01,0.5,1e-4},{0.1,rimu,1e-4}};
    for (auto c : cases) {
        double res[2][3];
        for (int dec = 0; dec < 2; dec++) {
            int every = dec ? 20 : 5;
            ArmKF f; f.r_enc = c.re; f.r_imu = c.ri; f.q_bias = c.qb; f.InitState(R[tare].e);
            double sm=0, smax=0; int sn=0; double pe=0; int pn=0;
            for (size_t i=tare;i<R.size();i++) {
                f.Predict(0.01, Eigen::Matrix<double,6,1>::Zero());
                bool encnow = ((i - tare) % every == 0);
                if (encnow && i > i0 && !still[i]) { auto a=f.GetFilteredAngles(); for(int j=0;j<5;j++){ double d=a[j]-R[i].e[j]; pe+=d*d; pn++; } }
                if (encnow) f.UpdateEncoders(R[i].e);
                std::array<bool,5> use; use.fill(ok[i]);
                if (c.ri < 1e8) f.UpdateImuAngles(J[i], use);
                if (i > i0 && still[i]) { auto a=f.GetFilteredAngles(); for(int j=0;j<5;j++){ double d=std::fabs(a[j]-R[i].e[j]); sm+=d; sn++; smax=std::max(smax,d);} }
            }
            res[dec][0]=sm/sn; res[dec][1]=smax; res[dec][2]=std::sqrt(pe/pn);
        }
        double w = (c.ri>1e8) ? 0 : c.re/(c.re+c.ri);
        std::cout << std::setw(8) << std::setprecision(2) << c.re << std::setw(8) << (c.ri>1e8 ? std::string("off") : [&]{std::ostringstream o; o<<std::fixed<<std::setprecision(2)<<c.ri; return o.str();}())
                  << std::setw(9) << std::setprecision(1) << 100*w << " %" << std::setw(13) << std::scientific << std::setprecision(0) << c.qb << std::fixed << " |" << std::setw(16) << std::setprecision(3) << res[0][0] << std::setw(7) << res[0][1]
                  << " | " << std::setw(26) << res[0][2] << std::setw(18) << res[1][2] << "\n";
    }
}
