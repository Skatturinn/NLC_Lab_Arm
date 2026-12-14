# Hello, __NAME__! 👋

Welcome to your NLC Lab Arm workspace. Everything in this folder is yours.

## What's here

```
users/__NAME__/
├── README.md      # this file - please keep it updated (see below)
├── Makefile       # one line: include ../common.mk  (don't edit)
├── src/           # your code: every .cpp here becomes its own program
│   └── example.cpp
└── build/         # compiled programs appear here (generated, don't edit)
```

## Start with `example.cpp`

`src/example.cpp` is a short, working program that:

1. starts the arm with `RobotInterface` (finds the ports, powers the arm,
   starts the encoder and IMU/UKF threads),
2. moves every joint to **0°** with `robot.Home()`,
3. prints the final encoder angles, the filtered (UKF) angles and the
   end-effector position,
4. stops the arm.

Read it first: it's the quickest way to see how the robot API is used.

```bash
make compile            # builds every src/*.cpp -> build/<name>
make run FILE=example   # runs build/example (KEEP CLEAR, the arm moves!)
```

## Building your own program

1. Create a new file in `src/`, for example `src/my_pid.cpp`.
2. Give it its own `int main()`. Each file is a separate program, so it
   won't clash with `example.cpp`.
3. Include what you need. The include paths are already set up:
   ```cpp
   #include "RobotInterface.hpp"   // arm + IMUs + UKF
   #include "Controllers.hpp"      // lab controllers (PID, ...)
   #include <Eigen/Dense>          // linear algebra
   ```
   You can also put your own `.hpp` helpers in `src/` and include them.
4. `make compile` builds it to `build/my_pid`; run it with `make run FILE=my_pid`.
5. `make clean` deletes `build/` if you want a fresh build.

Tip: `make -j4 compile` builds several files at once (each takes ~25 s).

## ✏️ Please explain what you're building

Fill in the section below and keep it up to date, so the rest of the lab
knows what's in this folder and can reuse it.

### My project

**Goal:** _what are you trying to do?_

**Programs:**

| File | What it does | Status |
|------|--------------|--------|
| `example.cpp` | Moves the arm to the zero position | working template |
|  |  |  |

**Notes / results:** _findings, parameters that worked, data files, etc._
