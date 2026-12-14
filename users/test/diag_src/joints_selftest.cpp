// Self-test of ImuJoints.hpp with synthetic IMUs: random joints, random mobile-base rotation,
// random BNO heading frames, real mountings. Recovered J1..J5 must equal the input.
#include <iostream>
#include <random>
#include "ImuJoints.hpp"
using namespace imujoints;
int main() {
    const Quat M[4] = {{0,1,0,0}, {0,0,0.70710678,0.70710678}, {0.5,0.5,-0.5,-0.5}, {0.5,0.5,-0.5,0.5}}; // arm, wrist, base, forearm
    std::mt19937 rng(1); std::uniform_real_distribution<double> U(-1, 1);
    auto randq = [&]{ return Normalize({U(rng),U(rng),U(rng),U(rng)}); };
    double worst = 0;
    for (int trial = 0; trial < 2000; ++trial) {
        double e0[6] = {U(rng)*60, U(rng)*60, U(rng)*60, U(rng)*60, U(rng)*80, 0};   // tare pose
        double e1[6] = {U(rng)*120, U(rng)*80, U(rng)*80, U(rng)*80, U(rng)*150, 0}; // later pose
        Quat B0 = randq(), B1 = randq();      // mobile base orientation at tare and later
        Quat G[4]; for (auto& g : G) g = randq(); // each BNO's own world frame
        auto links = [&](const double* e){ return std::array<Quat,4>{LinkArm(e), LinkWrist(e), Quat{1,0,0,0}, LinkForearm(e)}; };
        auto L0 = links(e0), L1 = links(e1);
        Quat ref[4], al[4];
        for (int k = 0; k < 4; ++k) {
            Quat q0 = Mul(Mul(G[k], Mul(B0, L0[k])), M[k]);   // sensor -> BNO world = G * base * link * mount
            Quat q1 = Mul(Mul(G[k], Mul(B1, L1[k])), M[k]);
            ref[k] = RefForTare(q0, M[k], L0[k]);
            al[k] = Aligned(q1, ref[k], M[k]);
        }
        auto j = JointsFromImus(al[2], al[0], al[3], al[1]);
        for (int i = 0; i < 5; ++i) worst = std::max(worst, std::fabs(std::remainder(j[i] - e1[i], 360.0)));
    }
    std::cout << "2000 random poses, moving base, random BNO frames: worst J1..J5 error " << worst << " deg\n";
    return worst < 1e-6 ? 0 : 1;
}
