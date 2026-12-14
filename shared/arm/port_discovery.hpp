#ifndef PORT_DISCOVERY_HPP
#define PORT_DISCOVERY_HPP

#include <iostream>
#include <string>
#include <vector>
#include <filesystem>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <chrono>

#include "MyCobotDirect.hpp"

namespace fs = std::filesystem;

struct RobotPorts {
    std::string arm_port;
    std::string imu_port;
};

// Fixed paths by USB chip (from Leo's jetcobot_Fall_26 override). These links in
// /dev/serial/by-id/ follow the device, so they stay right even when the ttyUSB
// numbers swap after a replug or reboot.
//   arm   : CH340  (USB id 1a86:7523)
//   ESP32 : CP2102 (USB id 10c4:ea60)
inline const char* const ARM_BY_ID_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0";
inline const char* const IMU_BY_ID_PORT =
    "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0";

// True if `port` is the ESP32's CP2102 (so the scan never mistakes it for the arm).
inline bool isEsp32Port(const std::string& port) {
    std::error_code ec1, ec2;
    fs::path a = fs::canonical(port, ec1), b = fs::canonical(IMU_BY_ID_PORT, ec2);
    return !ec1 && !ec2 && a == b;
}

inline RobotPorts autoDiscoverDevices() {
    RobotPorts found_ports;
    std::vector<std::string> candidate_ports;

    // 0. Preferred: the fixed by-id links. Only fall back to scanning if one is missing.
    {
        std::error_code ec;
        bool arm_ok = fs::exists(ARM_BY_ID_PORT, ec);
        bool imu_ok = fs::exists(IMU_BY_ID_PORT, ec);
        if (arm_ok && imu_ok) {
            found_ports.arm_port = ARM_BY_ID_PORT;
            found_ports.imu_port = IMU_BY_ID_PORT;
            std::cout << "Using arm port " << found_ports.arm_port << " -> "
                      << fs::canonical(ARM_BY_ID_PORT, ec).string() << std::endl;
            std::cout << "Using IMU port " << found_ports.imu_port << " -> "
                      << fs::canonical(IMU_BY_ID_PORT, ec).string() << std::endl;
            return found_ports;
        }
        std::cout << "by-id link missing for" << (arm_ok ? "" : " the arm (CH340)")
                  << (imu_ok ? "" : " the ESP32 (CP2102)") << "; falling back to scanning." << std::endl;
    }

    // 1. Scan /dev for USB serial devices
    try {
        for (const auto& entry : fs::directory_iterator("/dev")) {
            std::string filename = entry.path().filename().string();
            if (filename.find("ttyUSB") == 0 || filename.find("ttyACM") == 0) {
                candidate_ports.push_back(entry.path().string());
            }
        }
    } catch (...) {
        std::cerr << "Filesystem scanning error." << std::endl;
    }

    std::cout << "Scanning " << candidate_ports.size() << " candidate serial ports..." << std::endl;

    for (const std::string& port : candidate_ports) {
        std::cout << "  Testing port: " << port << "..." << std::endl;
        
        int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
        if (fd == -1) continue;

        struct termios tty;
        tcgetattr(fd, &tty);
        cfsetospeed(&tty, B500000);
        cfsetispeed(&tty, B500000);
        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);  // raw bytes
        tty.c_lflag = 0;
        tty.c_oflag = 0;
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 2; // 200ms timeout
        tty.c_cflag |= (CLOCAL | CREAD);
        tcsetattr(fd, TCSANOW, &tty);
        tcflush(fd, TCIFLUSH);

        bool is_imu = false;
        auto start = std::chrono::steady_clock::now();
        uint8_t prev_byte = 0x00;

        // FAST SCAN: Just look for the raw 0xAA 0xBB header stream (Max 800ms wait)
        while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(800)) {
            uint8_t buf[128];
            int n = read(fd, buf, sizeof(buf));
            for(int i = 0; i < n; ++i) {
                if (prev_byte == 0xAA && buf[i] == 0xBB) {
                    is_imu = true;
                    break;
                }
                prev_byte = buf[i];
            }
            if (is_imu) break;
        }
        close(fd);

        if (is_imu) {
            std::cout << "--> Identified IMU ESP32 on " << port << std::endl;
            found_ports.imu_port = port;
        } else if (found_ports.arm_port.empty() && !isEsp32Port(port)) {
            // Confirm it's the arm (Connect() only opens the port, so never label the ESP32 as the arm)
            mycobot::MyCobotDirect test_arm;
            if (test_arm.Connect(port, B1000000)) {
                std::cout << "--> Identified myCobot Arm on " << port << std::endl;
                found_ports.arm_port = port;
                test_arm.Disconnect();
            }
        }
    }

    return found_ports;
}

#endif
