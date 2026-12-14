# Adding the mobile base to the state estimate (proposal, 2026-12-14)

## What changes when the base moves
- The arm EKF already measures each IMU **relative to the base IMU** (q_meas,k = base⁻¹ · imu_k), so base yaw,
  pitch and roll cancel out of the joint estimates. The arm filter needs no new states.
- What the base adds is **where the arm's base is in the room**: a planar pose (x, y, ψ) plus, from the base
  IMU, its tilt (the floor may not be level).
- End effector in the room: `T_world_ee = T_world_base(x, y, ψ, tilt) · FK(θ)`.

## Proposed: a second, small filter (BaseEstimator), in its own thread like ArmEstimator
State (6): x, y [m], ψ [rad], v [m/s], ω [rad/s], b_g (base gyro z bias [rad/s]).

| step | model | rate |
|---|---|---|
| predict | x += v cosψ dt, y += v sinψ dt, ψ += ω dt; v, ω follow the commanded speeds with a lag (u = command) | 100 Hz |
| base gyro | z = ω + b_g (base IMU gyro, rotated to vertical with its tilt) | 50 Hz |
| base heading | z = ψ (base IMU quaternion yaw; IMUPLUS heading drifts ~0.5°/min, so low weight) | 50 Hz |
| wheel odometry (if the Pi reports it) | z = v, ω from the wheel speeds | Pi rate |
| accelerometer | not a position sensor (double integration drifts in seconds); used to detect slip and to raise the IMU noise during hard accelerations | 50 Hz |

Without wheel odometry, x and y come only from the commanded speeds and drift. That's fine for
teleop, but it's not a position fix: a marker or camera would be needed for that later.

## Effect of base motion on the arm IMUs
- BNO055 IMUPLUS estimates tilt from gravity. Base acceleration tilts every IMU's estimate the same way, so it
  mostly cancels in the relative measurement, but not fully (each IMU sits at a different height and turns differently).
- Plan: while the base is accelerating, raise the arm EKF's IMU noise (r_imu) in proportion to |a|; the gate (5°)
  already rejects big errors. The encoders are unaffected.
- Test needed: drive the base with the arm still and log the arm EKF's tilt-error states.

## What I need from you before writing the interface
1. The Pi's serial link: port (USB-UART adapter or Pi USB gadget?), baud, command format
   (e.g. `F 50\n`?), and whether it replies or streams anything.
2. Does the Pi report wheel speeds or encoder counts? (This decides whether x, y can be trusted.)
3. Wheel radius, wheel separation, drive type (2-wheel differential? 4-wheel skid-steer? mecanum?).
4. Where the arm base sits on the platform (offset from the platform's turning centre), and whether the
   BASE IMU is on the arm base (it is today: slot 2, mux ch0).

## Code layout (after the answers)
- `BaseInterface.hpp`: serial to the Pi (port discovery must skip the arm's CH340 and the ESP32's CP2102).
- `BaseEstimator.hpp`: the filter above, thread started by RobotInterface::Start() when a base is found.
- RobotState: `base_pose` (x, y, ψ), `base_velocity` (v, ω), `ee_world_pos` / `ee_world_orientation`.

---
## Update 2026-12-14: wheel encoders + IMU acceleration/velocity in all directions

Hardware: Pi 4; 4 wheels, each on its own Pololu #4693 37Dx70L 50:1 24 V gearmotor (64 CPR quadrature encoder on the motor
shaft -> 3200 counts per wheel turn = 0.150 mm of travel per count; no-load 200 RPM = 1.6 m/s); wheel diameter 6 in (152.4 mm), width 1.75 in, front-back 4.5 in (114 mm), left-right 11.5 in (292 mm).
Link: proposal_firmware/pi_base/serial_teleop.cpp (+ .diff) adds encoder counting and a 50 Hz telemetry packet;
proposal_headers/BaseInterface.hpp sends commands and reads it (tested on a virtual port: diag_src/base_link_test.cpp).

Base IMU at rest (30 s, logs/base_imu_still.csv): linear acceleration bias -0.019 / -0.008 / +0.025 m/s^2,
noise 0.011-0.013 m/s^2; gyro bias ~0.002 deg/s, noise 0.08-0.15 deg/s. Integrated alone, that bias gives
0.6 m/s of velocity and 8 m of position error in 30 s. That's why acceleration has to be paired with wheel
speed and with "the base is stopped".

Filter (BaseEstimator), body frame of the cart, 100 Hz:
  state: x, y, yaw | v_forward, v_side, v_up | accel bias (3) | gyro z bias | wheel scale (counts -> m)
  predict:  v += (a_imu - bias - centripetal(omega, IMU offset)) dt ;  yaw += (g_z - b_g) dt ;  x, y from v and yaw
  update, wheels:      v_forward = wheel_scale * mean wheel speed           (every telemetry packet, 50 Hz)
  update, stopped:     v = 0 (all 3) when every wheel count is still and PWM = 0   (zero-velocity update)
  update, constraints: v_side ~ 0 (loose while turning: skid-steer scrubs), v_up ~ 0 (floor)
  update, heading:     yaw from the base IMU quaternion (low weight: drifts ~0.1 deg/min at rest)
Why moving the base fixes errors: when stopped, a reading of v = 0 shows the accelerometer bias directly;
while driving, the difference between integrated acceleration and wheel speed shows slip (wheels turning faster
than the cart moves) and the wheel scale. The IMU gives the fast, all-direction part (accelerations,
short-term velocity, slip, bumps); the wheels and stops keep it from drifting.
Caveat: the BNO055 removes gravity using its own tilt; 1 deg of tilt error leaks 0.17 m/s^2 into the
horizontal acceleration (10x the bias above). It shows up as a slowly changing bias, which the stops and the
wheels keep re-estimating.

First test once the Pi patch is in: turn each wheel exactly 10 turns by hand and read the counters. That gives
a check of 3200 counts per wheel turn (50:1) and which pin pair belongs to which wheel.
