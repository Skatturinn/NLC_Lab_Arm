# NLC Lab Arm

Shared workspace for the myCobot 280 (Jetson) arm. Everyone uses the same
robot code in `shared/` and keeps their own experiments in `users/<name>/`.
Every folder has its own `README.md` with more detail; this page is the map.

## Getting started

```bash
make user NAME=alice          # creates users/alice/ with src/example.cpp
cd users/alice
make compile                  # builds every src/*.cpp
make run FILE=example         # moves the arm to all-zero joints
```

## Map

```
NLC_Lab_Arm/                    ← top folder: manage users, build everything
├── Makefile
├── README.md                   ← this file
├── templates/                  ← what a new user gets (no commands here)
│   ├── example.cpp             ←   starter program: moves the arm to zero
│   └── user_README.md          ←   starter README (hello + "what I'm building")
├── shared/                     ← code everyone uses, auto-included (no commands here)
│   ├── arm/
│   │   ├── RobotInterface.hpp  ←   main API: Start(), Home(), SendAngleCommand(), Stop()
│   │   ├── MyCobotDirect.hpp   ←   low-level arm serial link
│   │   ├── ImuSensor.hpp       ←   reads the ESP32 IMU packets
│   │   └── port_discovery.hpp  ←   finds the arm and ESP32 ports
│   └── controllers/
│       └── Controllers.hpp
├── users/
│   ├── common.mk               ← THE build rules shared by every user's Makefile
│   └── <name>/                 ← one folder per user
│       ├── Makefile            ←   one line: include ../common.mk
│       ├── README.md           ←   describe what you're building (please fill it in!)
│       ├── src/                ←   your .cpp files (each one becomes a program) + .hpp helpers
│       └── build/              ←   your compiled programs (generated)
└── ESP32/                      ← IMU board firmware and IMU tools
    ├── Makefile
    ├── README.md
    ├── src/
    │   ├── imu_firmware.cpp    ←   normal firmware                 (make flash)
    │   ├── imu_diag.cpp        ←   test one IMU on its own         (make imu_diag)
    │   └── ESP32_3IMU.ino      ←   original Arduino sketch, unedited (make flash-ino)
    ├── tools/
    │   ├── Makefile            ←   forwards to ../Makefile
    │   └── imu_monitor.cpp     ←   live view of the IMUs
    └── build/                  ←   generated
```

## Commands by folder

### `NLC_Lab_Arm/` (top folder)

| Command | What it does |
|---|---|
| `make help` | Lists these commands |
| `make user NAME=alice` | Creates `users/alice/` with `example.cpp`, a README and a Makefile |
| `make deluser NAME=alice` | Deletes a user after you type the name to confirm (`CONFIRM=alice` skips the prompt) |
| `make users` | Lists the users |
| `make compile` | Builds every user's programs |
| `make clean` | Deletes every `build/` folder (users + ESP32) |
| `make esp32-flash` | Same as `make flash` in `ESP32/` |
| `make esp32-flash-ino` | Same as `make flash-ino` in `ESP32/` |
| `make imu_monitor` / `make clear-faults` / `make remove-faults` | Same as in `ESP32/` |

### `users/<you>/` (where you do your own work)

| Command | What it does |
|---|---|
| `make compile` (or just `make`) | Builds each `src/*.cpp` into its own program: `src/foo.cpp` → `build/foo` |
| `make list` | Lists your programs |
| `make run FILE=example` | Builds and runs `build/example`. **This moves the arm.** |
| `make clean` | Deletes your `build/` |

### `ESP32/` (IMU board)

These commands only open the ESP32's port (CP2102, USB ID `10c4:ea60`). They
refuse the arm's port (CH340, `1a86:7523`) and any port that's already in use.

| Command | What it does |
|---|---|
| `make help` | Lists these commands |
| `make flash` | Builds and flashes the normal firmware (ARM ch6, WRIST ch5, BASE ch0, FOREARM ch2) |
| `make compile` | Builds the normal firmware without flashing |
| `make imu_monitor` | Live view of all 4 IMUs: status, rate, quaternion, roll/pitch/yaw. Ctrl+C to quit |
| `make imu_monitor ARGS=10` | Runs for 10 s and prints plain lines instead |
| `make clear-faults` (or `remove-faults`) | Clears channels the firmware saved as faulty. Run it if an IMU stays MISSING after you fix its wiring |
| `make imu_diag` | Flashes the single-IMU test firmware (IMU on GPIO 25/26) and prints its report. Run `make flash` afterwards to go back to normal |
| `make flash-ino` | Flashes the original Arduino `.ino` (needs arduino-cli) |
| `make compile-ino` / `make compile-diag` | Build those without flashing |
| `make port` | Shows which port the ESP32 is on |
| `make clean` | Deletes `ESP32/build/` |

### `ESP32/tools/`

`make imu_monitor`, `make clear-faults`, `make remove-faults` and `make clean`
work here too (they run the same commands in `ESP32/`).

## Common tasks

- **New lab member:** `make user NAME=alice` (top folder) → `cd users/alice` → `make compile` → `make run FILE=example`.
- **New program:** add `src/myprog.cpp` with its own `main()` → `make compile` → `make run FILE=myprog`.
- **Check the IMUs:** `make imu_monitor` from the top folder, `ESP32/` or `ESP32/tools/`.
- **An IMU shows MISSING after you fixed its wiring:** `make clear-faults`, then `make imu_monitor`.
- **Test a new IMU board:** wire it to GPIO 25/26 → `make imu_diag` in `ESP32/` → `make flash` to go back to normal.
- **Remove a lab member:** `make deluser NAME=alice` (top folder).

## Rules of the build

- **Each `src/*.cpp` is its own program**: `src/foo.cpp` builds to `build/foo`.
  Every file can have its own `main()`.
- `#include "RobotInterface.hpp"`, `"Controllers.hpp"` etc. just work; so do
  any `.hpp` files you put in your own `src/`.
- Eigen and pthread are already set up. Edit `users/common.mk` if you need
  a new library (that change applies to everyone).
- Each file takes ~25 s to compile (Eigen). Use `make -j4 compile` to build
  several at once.
- Change `shared/` only if the change helps everyone, and tell the lab first.
  Keep personal versions in your own `src/`.

## Using the arm (`RobotInterface`)

```cpp
RobotInterface robot;
if (robot.Start() != 0) return 1;          // finds ports, powers arm, starts threads
robot.SendAngleCommand({0,0,0,0,0,0}, 30); // joint angles [deg], speed 1-100
RobotState s = robot.GetState();           // raw_encoders, ukf_angles, joint_velocities,
                                           // raw_imu_q2/q5, cartesian_pos, cartesian_orientation
robot.Home();                              // go to zero + re-tare IMUs
robot.Stop();
```

`Start()` needs both the arm and the ESP32 IMU board plugged in.
`RobotInterface` reads IMU slot [0] (ARM → `q_imu2`) and slot [1] (WRIST → `q_imu5`);
a missing IMU arrives as all zeros.
