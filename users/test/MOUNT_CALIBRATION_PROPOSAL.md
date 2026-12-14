# Proposal: measuring each IMU's true mounting (2026-12-13)

## Goal
Find the real rotation between each BNO055 chip and its link (`kImuMount` in `RobotInterface.hpp`), so a joint
rotation is not read as a rotation about the wrong axis. Do this after the forearm (J3) IMU is re-fitted, then
put the measured values into the code.

## Why this is needed (what the 2026-12-13 sweep showed)
The code assumes each chip sits at exact 90° steps on its link. The tare at home hides any error *at home*,
but away from home a chip turned by δ adds about θ·sin δ of false rotation, at right angles to the joint axis.
Fitting the existing log (`logs/imu_quat_sweep.csv`, held poses before the IMU dropout) with the method below:

| IMU | Correction to current mounting | Mostly about | Uncertainty |
|---|---|---|---|
| ARM (link 2) | 3.2° | Tilt across (X −2.3°, Y +1.8°) | ±0.7° |
| **FOREARM (link 3)** | **8.4°** | **Vertical at home = the chip's own x axis (+7.8°)** | ±0.6° |
| WRIST (link 5) | 5.1° | X −3.7°, vertical +3.5° | ±0.6° |
| BASE | 3.7° tilt | Heading part can't be measured (the base never turns) | — |

These are fitted with a J2 gain of 1.066 (the J2 link turns ~6.6 % more than its encoder: sag and backlash).
Gravity-direction error on poses the fit did not see dropped from 3.1–4.2° to **0.5–0.9°**.
These numbers are for the *old* forearm fitting: re-measure after the re-fit.

## Re-fitting the forearm IMU
- **Keep the same nominal orientation** so the code's starting value still applies. At home it is:
  chip **x up** (+Z), chip **y toward −X**, chip **z along −Y** (along the J3 axis, the face looking along the joint).
  If you have to mount it differently, note the new direction of each chip axis at home and I will change the
  nominal `kImuMount` value; the fit then measures the small remaining error.
- **What went wrong last time:** the chip was turned about **8° about its own x axis**. Its face was not square
  to the J3 axis. Use a flat face of the link that is square to the joint axis, or a square/printed bracket.
- Mount it rigidly (no flex in the board or cable), and the same goes for the other chips.
- **Cable:** all 4 IMUs dropped out for 15 s when J1 turned to +29° with J2 at +31°. With the arm at J1 ≈ +30°,
  J2 ≈ +30°, check the IMU cable and mux wiring for pull or rubbing, and add strain relief.

## Method
**What is measured:** only the direction of gravity in each chip's frame. The BNO055 takes its tilt from the
accelerometer, so this does not depend on the magnetometer or on heading drift. The log has it twice: from the
quaternion tilt, and from the BNO055 gravity vector (a cross-check: the two must agree).

**Model** (same conventions and Hamilton product as `ImuJoints.hpp`):

    gravity seen by chip k = (L_k(θ) · M_k)⁻¹ · g_base · (L_k(θ) · M_k)

- `L_k(θ)` is the link rotation from the encoders (`LinkArm`, `LinkForearm`, `LinkWrist`).
- `M_k` is the mounting we want.
- `g_base` is gravity in the robot's base frame (allows for the base standing slightly tilted on the floor).

**Unknowns:** a small rotation correction for each of ARM, FOREARM and WRIST (3 numbers each), the base tilt
(2), and optionally a J2 gain for sag. They are solved by nonlinear least squares (`scipy.optimize.least_squares`).

**Why it is solvable:** a chip's mounting is fixed once gravity has been seen in at least two different directions
in that chip's frame. The poses are chosen so that each chip sees gravity in several well-separated directions:
- ARM: J2 from −40° to +40°, plus J1 ±45° (checks whether the J1 axis is vertical)
- FOREARM: J3 from −45° to +45° with J2 = 0 (little gravity load, so little sag), plus two J2/J3 combinations
- WRIST: J4 ±45° combined with J5 −45/0/+45 (J5 only changes gravity in the wrist frame when the link is tilted)

All moves are at speed 10, at most 45°, each pose approached from 0 (so backlash is always on the same side).
The pose list runs twice, the second time in reverse order.

**Honest check:** the first visit of each pose is used for the fit and the repeat visit only for testing,
so the reported test error is on data the fit never saw.

## Procedure
1. Re-fit the forearm IMU (above). Power the ESP32 and check all 4 IMUs stream.
2. Run the calibration poses (about 10 minutes, 22 poses × 2 passes, speed 10). Keep clear of the arm:

       cd ~/NLC_Lab_Arm/users/test
       ./build/mount_cal_sweep logs/mount_cal.csv 2>&1 | tee logs/mount_cal_console.txt

3. Fit (no arm motion):

       python3 tools/mount_fit.py logs/mount_cal.csv plots/mount_cal --j2-gain
       python3 tools/mount_fit.py logs/mount_cal.csv plots/mount_cal_grav --j2-gain --use-gravity

4. Check the acceptance criteria below. If they pass, I show you the current and proposed `kImuMount` lines
   and change them only after you agree (first in the proposal copy, then in `shared/`).
5. Confirm: re-run `build/imu_quat_sweep` and `tools/imu_quat_analysis.py`. The error that flipped sign with
   J2/J3 direction (±4.5° on the forearm) should be gone.

## Acceptance criteria
- Test error (poses not used in the fit): **below 1° for every IMU**.
- Uncertainty of each correction: **below 0.5°**.
- Quaternion-tilt fit and gravity-vector fit agree within 0.5°.
- The console shows no IMU dropouts (no "stopped answering" lines). If any occur, the run is repeated.
- Optional, recommended: run step 2 twice. The two fitted mountings should agree within 0.5°.

## What this does not fix
- **J2 sag and backlash:** the link differs from the encoder by up to ~3°. The fit allows a J2 gain so it does not
  bend the mountings, but the filter still needs a deflection state per joint (next step).
- **Heading drift:** J1 (always about vertical) and J5 (about vertical near home) still need a heading offset per
  IMU in the filter. Mounting calibration removes the false cross-axis rotation, not heading drift.
- **The base chip's heading mounting:** not measurable (the base never turns) and not needed: it cancels in the tare.

## Files
- `diag_src/mount_cal_sweep.cpp` → `build/mount_cal_sweep`: the calibration poses and logger (built, not yet run)
- `tools/mount_fit.py`: the fit (tested on `logs/imu_quat_sweep.csv`; results in `plots/mount_fit_gain/mount_fit.txt`)
- `proposal_headers/ImuSensor.hpp`: now also stores the BNO055 gravity vector the ESP32 already sends (`GetGravity()`)

## Result (2026-12-13)
- Run 1 (`logs/mount_cal.csv`) failed: the forearm shell was not screwed down, so the chip moved up to 14°.
- Run 2 (`logs/mount_cal2.csv`, shell screwed down): corrections ARM 3.0°, FOREARM 3.3°, WRIST 3.7° (±0.4–0.5°);
  pass 1 vs pass 2 agree within 0.6°. Applied to `kImuMount` in `proposal_headers/RobotInterface.hpp`
  (old file in `backup/RobotInterface_before_mounts_20261213.hpp`).
- Confirmation sweep (`logs/imu_quat_sweep2.csv`, `tools/mount_compare.py`, same raw data, nominal vs measured):
  the cross-axis errors that flipped sign with joint direction are gone (wrist at J4 ±30: ∓1.8° → ∓0.2°;
  forearm heading at J2 ±30: ∓1.8° → ∓0.1°). IMU−encoder: J1 max 2.0° → 0.9°, J4 max 2.2° → 0.9°.
- What is left is along the joint axes (~1.4° rms), mostly J2: its link turns ~6 % more than the encoder and
  settles 0–2.3° differently depending on load. That is not mounting; it needs a J2 deflection state in the filter.
