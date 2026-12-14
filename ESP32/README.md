# ESP32/

Firmware for the ESP32 IMU board that `RobotInterface` reads. There are two
versions that do the same job and send the **same bytes**, so the Jetson
side (`shared/arm/ImuSensor.hpp`) works with either one.

| File | Framework | Build / flash |
|------|-----------|---------------|
| `src/imu_firmware.cpp` | **Native ESP-IDF** (no Arduino, no Adafruit) | `make compile` / `make flash` |
| `src/ESP32_3IMU.ino` | Arduino + Adafruit BNO055 (original, 3 IMUs; its packet no longer matches `ImuSensor.hpp`) | `make compile-ino` / `make flash-ino` |

```bash
make imu_monitor # compile + run the live arm/wrist/base IMU view (Ctrl+C to quit)
make port        # which /dev/ttyUSB* is the ESP32? (read-only)
make clear-faults # forget a saved bad IMU channel (see below)
make compile     # native .cpp -> build/native/{bootloader,partitions,imu_firmware}.bin
make flash       # compile + flash over USB serial
make flash-ino   # same, using the original .ino
make clean       # delete build/
```

From the repo root, `make esp32-flash` and `make esp32-flash-ino` do the same.

## What the firmware does

- Reads **4 × BNO055** IMUs (I2C `0x28`) through a TCA9548A multiplexer
  (`0x70`) on SDA = GPIO 21 / SCL = GPIO 22. Mux channels: arm = 6, wrist = 5, base = 0,
  forearm = 2 (the original `.ino` reads only 3, and uses 4 for the wrist).
- **Packet slot order** (native firmware): `sensors[0]` = **arm** (link 2, after J2),
  `sensors[1]` = **wrist** (link 5, after J5), `sensors[2]` = **base** (mobile base),
  `sensors[3]` = **forearm** (link 3, after J3; added 2026-12-09). New IMUs are appended so
  existing slot numbers never change. `shared/arm/ImuSensor.hpp` (`NUM_IMUS = 4`) parses this.
  **The `.ino` sends the old 3-IMU packet (base first)**, so it doesn't work with `RobotInterface`.
- Sends one 235-byte binary packet every 20 ms on USB serial at **500000 baud**:

```
0xAA 0xBB | uint32 ms | 4 × {double quat[4] wxyz, float linAcc[3], float gravity[3], uint8 calib} | uint8 XOR checksum
             (slots: arm, wrist, base, forearm)
```

## Boot diagnostics (native firmware)

At boot, before streaming, `imu_firmware.cpp` prints text lines at 500000 baud:

```
MSG,PREV_BOOT: last boot got to '...'                         <- how far the previous 2 boots got (saved in flash)
MSG,LINES: SDA pullup/pulldown=1/1  SCL pullup/pulldown=1/1   <- 1/1 healthy, 1/0 wire loose, 0/0 held low (unpowered board / short to GND)
MSG,BUS: ... found: 0x70                                       <- every I2C address that answers
MSG,SCAN: mux=ok ARM(ch6)=ready WRIST(ch5)=ready BASE(ch0)=ready FOREARM(ch2)=ready  <- each channel in use
MSG,FAULT: WRIST IMU (mux ch 5) pulls SDA/SCL to ground       <- that IMU killed the bus (see below)
MSG,SKIP: WRIST IMU (mux ch 5) is disabled ...                 <- skipped because of an earlier fault
MSG,ERROR: ARM (mux ch 6) failed at '<step>': <error>, retrying <- setup problem, retried every 1 s
MSG,OK: streaming 4/4 IMUs (ARM WRIST BASE FOREARM)
```

The Jetson parser skips these lines (it only looks for `0xAA 0xBB` packets).

### An IMU that kills the bus

A faulty or unpowered IMU drags SDA/SCL to ground as soon as the mux switches
its channel in. The mux keeps that channel switched in through ESP32 resets,
so the bus stays dead until **USB power is removed**. The firmware handles this:

1. It notices, saves that channel in flash, and reports `MSG,FAULT`.
2. After a power cycle (unplug the ESP32 USB for 5 s), it **skips that channel**
   and streams the others.
3. Once the IMU is fixed, run `make clear-faults` and power-cycle to bring it back.

### A missing IMU

An IMU that doesn't answer at boot (3 quick attempts) or stops answering while
streaming (5 failed reads in a row) gets **all zeros** in its slot: quaternion,
acceleration, gravity, calibration. The other IMUs keep streaming at 50 Hz.

**Hot-plug:** every 2 s the firmware checks the missing IMUs. Plug one in while it
runs and it starts streaming by itself (that IMU's setup pauses the stream for about
1.3 s). Unplugging one while it runs just makes it missing. If handling cables
makes the whole bus drop out, the firmware waits for it to come back and restarts;
that is **not** saved as a fault. Only the boot-time check, which switches in one
channel at a time, saves a fault.
A zero quaternion isn't a valid rotation, so it can't be mistaken for data.
On the Jetson, `ImuState::GetNormalizedQuaternion()` turns it into identity
(1,0,0,0) instead of dividing by zero; use `GetRawQuaternion()` and check for all
zeros to detect a missing IMU.

## Seeing the data: `make imu_monitor`

`tools/imu_monitor.cpp` reads the stream through `shared/arm/ImuSensor.hpp` (the
same parser `RobotInterface` uses) and shows each IMU live: status
(OK / MISSING / STALE), rate, quaternion, roll/pitch/yaw and linear acceleration.
It opens only the ESP32's port, picked by USB ID like `make flash`.
It works from `ESP32/` or from `ESP32/tools/`.

```bash
make imu_monitor           # compile (if needed) + run, live; Ctrl+C to quit
make imu_monitor ARGS=10   # 10 s of plain lines (for logs)
```

Note: a plain `open()` of the port (what `port_discovery.hpp`, `ImuSensor.hpp` and
`serial_reader.cpp` do) does **not** reset the ESP32: data arrives within about 20 ms.
Tools that toggle DTR/RTS (pyserial, arduino-cli, esptool) do reset it. A boot
takes about 2 s, or about 3.3 s with an IMU missing.

If you change the packet layout, update **both** firmware files and
`shared/arm/ImuSensor.hpp` together.

## Testing one BNO055 on its own: `make imu_diag`

For a suspect IMU. Wire it **straight to the ESP32**, without the multiplexer, so it
can't take down the main bus:

| IMU pin | ESP32 |
|---|---|
| SDA | GPIO 25 |
| SCL | GPIO 26 |
| VIN | 3V3 |
| GND | GND |

```bash
make imu_diag    # flashes the diagnostic firmware and prints its report (40 s)
make flash       # afterwards: put the normal IMU firmware back
```

The report covers the line levels before any traffic, whether it answers (0x28/0x29,
and it tries SDA/SCL swapped too), its chip/sensor IDs and firmware version, the
BNO055's own status, error code and **self-test** (accel, mag, gyro, processor),
each setup step one at a time (with a `!!` line if SDA/SCL get stuck low after a
step), and 10 live data reads. The last line says whether the IMU works on its own bus.
While the diagnostic is flashed, the arm and base IMUs don't stream.

## Flashing safely (the arm is on serial too)

Both the arm and the ESP32 show up as `/dev/ttyUSB*`, and the numbers can swap
after a reboot. The flash targets never guess:

- They pick the ESP32 by **USB ID** (`ESP32_USB_ID = 10c4:ea60`, CP2102 bridge),
  read from sysfs without opening any port.
- They stop unless exactly one device matches.
- They **refuse the arm's USB ID** (`1a86:7523`, CH340), even if you pass `PORT=` by hand.
- They refuse if the port is open (e.g. a robot program is running).

If the board changes, run `make port` and set `ESP32_USB_ID=` or `PORT=`.

## How the native build works

No ESP-IDF install is needed. The Makefile reuses what the arduino-cli
`esp32` core already installed in `~/.arduino15/packages/esp32/`:

| Piece | From |
|-------|------|
| Compiler | `tools/esp-x32/*/bin/xtensa-esp32-elf-g++` |
| ESP-IDF v5.5 (prebuilt libs, headers, linker scripts, bootloader) | `tools/esp32-libs/*` |
| `.elf` → `.bin`, flashing | `tools/esptool_py/*/esptool` |
| Partition table | `hardware/esp32/*/tools/partitions/default.csv` |

The steps: `.cpp` → `.o` → `.elf` → `imu_firmware.bin`, plus `bootloader.bin` and
`partitions.bin`. `esptool` writes them to 0x1000 / 0x8000 / 0xe000 / 0x10000,
the same layout as the Arduino build, so you can switch between the two freely.

Size: the native app is about 240 KB against about 300 KB for the `.ino`. Most
of what's left is the ESP-IDF base itself (libc, FreeRTOS, startup, drivers),
fixed by the prebuilt `sdkconfig`. Shrinking it further would need a full
ESP-IDF install with a custom `sdkconfig`.

Libraries for the `.ino` build: Adafruit BNO055, Adafruit Unified Sensor,
Adafruit BusIO (already installed).
