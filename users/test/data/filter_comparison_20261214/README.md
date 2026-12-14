# Arm filter comparison, 2026-12-13/14 — decision: EKF + gyro

Question: which joint-state filter for the myCobot arm (encoders + 4 BNO055 IMUs, IMUPLUS mode)?
Test: hide the encoders from the filter (1/3/5 s dropouts) and score the filter against the encoder
readings it did not get, while the arm moves. Encoders working: every filter tracks to ~0.40 deg rms.

## Results
| filter | live, 3 s dropout rms | live, first 1 s | live worst | offline 1/3/5 s |
|---|---|---|---|---|
| ArmKF + gyro | 0.823 | 0.836 | 4.96 | 0.523 / 0.681 / 0.707 |
| **EKF + gyro** | 0.841 | **0.779** | **4.79** | **0.507 / 0.668** / 0.721 |
| UKF + gyro | 0.841 (= EKF) | 0.779 | 4.79 | 0.507 / 0.668 / 0.721 |
| ArmKF, no gyro | 0.985 | 0.913 | 5.34 | 0.626 / 0.788 / 0.859 |
| EKF, no gyro | 0.955 | 0.855 | 5.19 | 0.582 / 0.759 / 0.833 |

Tie between ArmKF and EKF; the gyro is worth 12-16 %; UKF identical to EKF at 6x the cost.
EKF chosen: physically meaningful drift states (heading, tilt per IMU; backlash per joint) instead of 5 catch-all offsets.

## Folders
- `plots/` 1 live bars, 2 error vs time in dropout, 3 per joint, 4 one example dropout, 5 offline replay; `live_summary.csv`
- `logs/` `filters_live.csv` (fair live run, all filters with gyro), `filters_live_v1.csv` (first live run: only ArmKF had gyro - unfair),
  `live_quat*.csv` (demo run with quaternions; IMU bus fault at 164 s), `gyro_sweep_*.csv` (recorded sweeps used offline),
  `live_gyro_on/off.csv` (gyro A/B with encoders on), `demo.csv` (19 min demo, IMU error vs angle)
- `results/` text output of every replay / grid
- `code/` the exact code used (copies): `filters_live.cpp`, `fk_filter_compare.cpp`, `FkQuatFilter.hpp`, `ArmKF.hpp`, scorer, plotter

Regenerate plots: `python3 tools/plot_filter_comparison.py` (from users/test).

## Blind test (no encoders after the first 5 s, arm moving 5 min) — `logs/blind_5min.csv`, plots 6 and 7
| filter | rms per minute 1..5 [deg] | worst |
|---|---|---|
| ArmKF + gyro | 1.63 2.74 5.07 6.88 9.10 | 18.0 |
| ArmKF, no gyro | 1.14 1.59 2.36 3.35 4.50 | 11.2 |
| **EKF + gyro** | **1.36 1.45 1.37 1.79 1.92** | 6.9 |
| EKF, no gyro | 1.46 1.55 1.46 1.80 1.90 | 6.6 |
| UKF + gyro | = EKF + gyro | 6.9 |
ArmKF's offsets random-walk with nothing to anchor them (J3 +15, J4 -13 after 5 min: the subtraction chain);
the EKF stays bounded: gravity anchors tilt (J2-J4 within ~1.5 deg), only J1 heading drifts (~ -2.5 deg after 5 min).

## Timing grid (offline, EKF + gyro) — `results/timing_grid.txt`
Encoder staleness 0-30 ms and gyro delay 15-60 ms: best scores at 0 ms / 15 ms, but the score's reference IS the
(stale) encoder, so this test is biased toward enc_lag 0 and cannot settle the true staleness.
