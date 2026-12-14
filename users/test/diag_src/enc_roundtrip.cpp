// enc_roundtrip.cpp : how long GetAngles takes (request sent -> reply parsed). Reads only, the arm does not move.
#include <iostream>
#include <vector>
#include <algorithm>
#include <chrono>
#include <thread>
#include "MyCobotDirect.hpp"
int main() {
    mycobot::MyCobotDirect robot;
    if (!robot.Connect("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0", B1000000)) { std::cerr << "no arm port\n"; return 1; }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::vector<double> ms; int fail = 0;
    for (int i = 0; i < 200; i++) {
        mycobot::Angles a;
        auto t0 = std::chrono::steady_clock::now();
        bool ok = robot.GetAngles(a);
        auto t1 = std::chrono::steady_clock::now();
        if (ok) ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count()); else fail++;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::sort(ms.begin(), ms.end());
    double mean = 0; for (double v : ms) mean += v; mean /= ms.size();
    std::cout << "GetAngles round trip over " << ms.size() << " reads (" << fail << " failed): mean " << mean
              << " ms, min " << ms.front() << ", median " << ms[ms.size() / 2] << ", 95% " << ms[ms.size() * 95 / 100]
              << ", max " << ms.back() << std::endl;
}
