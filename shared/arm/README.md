# shared/arm/

Everything needed to talk to the myCobot 280 and the ESP32 IMU board.
Most people only need **`RobotInterface.hpp`**, which pulls in the others.

| File | What it is |
|------|------------|
| `RobotInterface.hpp` | **Main API.** Starts the arm and IMUs, runs a 20 Hz encoder/command thread and a 100 Hz IMU + 12-state UKF thread, computes forward kinematics (DH parameters for the 280). |
| `MyCobotDirect.hpp` | Low-level serial driver for the arm (`mycobot::MyCobotDirect`): `Connect`, `PowerOn`, `GetAngles`, `WriteAngles`, `WriteCoords`, `StopRobot`, ... |
| `ImuSensor.hpp` | Reads the ESP32 packet stream (`sensor::ImuMultiplexer`, 3 BNO055 IMUs), with mounting rotation and tare. |
| `port_discovery.hpp` | `autoDiscoverDevices()` returns `{arm_port, imu_port}`. It uses the fixed `/dev/serial/by-id/` links (arm = CH340 `usb-1a86_USB_Serial…`, ESP32 = CP2102 `usb-Silicon_Labs_CP2102…`), which stay right when ttyUSB0/1 swap; it only scans the ports if a link is missing. |

## RobotInterface quick reference

```cpp
#include "RobotInterface.hpp"

RobotInterface robot;
if (robot.Start() != 0) return 1;           // needs the arm AND the ESP32 plugged in

mycobot::Angles target = {0, 0, 0, 0, 0, 0}; // degrees, joints 1-6
robot.SendAngleCommand(target, 30);          // speed 1-100, queued and sent by the IO thread

RobotState s = robot.GetState();             // thread-safe snapshot
// s.raw_encoders, s.ukf_angles, s.joint_velocities      (deg, deg/s)
// s.raw_imu_q2, s.raw_imu_q5                            (w,x,y,z quaternions)
// s.cartesian_pos (m), s.cartesian_orientation          (from forward kinematics)

robot.Home();   // go to all-zero joints (15 s timeout) and re-tare the IMUs
robot.Stop();   // also called by the destructor
```

Other helpers: `ForwardKinematics(q_deg)`, `GetTransform(q_deg, LINKS[i])`,
`ComputeDhQuaternion2/5(...)`.

## Notes

- Use one connection per program: don't use `RobotInterface` and
  `MyCobotDirect` on the same port at once.
- Commands go out at 20 Hz, so sending faster just queues them up.
