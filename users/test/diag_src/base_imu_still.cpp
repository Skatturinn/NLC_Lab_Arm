// base_imu_still.cpp : 30 s of the BASE IMU (slot 2) at rest: linear acceleration + gyro, for bias / noise.
#include <fstream>
#include <iostream>
#include <thread>
#include "ImuSensor.hpp"
#include "port_discovery.hpp"
int main(int argc, char** argv) {
    const double dur = argc > 1 ? std::atof(argv[1]) : 30.0;
    sensor::ImuMultiplexer mux("/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0", B500000);
    mux.Start();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::ofstream log("logs/base_imu_still.csv");
    log << "t,esp_ms,ax,ay,az,gx,gy,gz\n";
    const auto t0 = std::chrono::steady_clock::now(); uint32_t last = 0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::duration<double>(dur)) {
        auto& b = mux.imu_array[2];
        const uint32_t ts = b.GetTimestamp();
        if (ts != last) { last = ts; auto g = b.GetGyro();
            log << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "," << ts << "," << b.GetAccelX() << ","
                << b.GetAccelY() << "," << b.GetAccelZ() << "," << g[0] << "," << g[1] << "," << g[2] << "\n"; }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    mux.Stop();
    return 0;
}
