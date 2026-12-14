#!/usr/bin/env python3
"""gazebo_score.py DIR : joint tracking RMSE of the Gazebo PID / secant runs (experiment_data/{pid,secant}_run_N.csv).
Column note: data_logger.py wrote the pose list into target_x, so the real layout is
t, [x,y,z], (2 unused), then per joint: actual, target, command (forward_position_controller position, not velocity)."""
import sys, csv, glob, re, numpy as np
res = {}
for f in sorted(glob.glob(sys.argv[1] + "/*_run_*.csv")):
    m = re.search(r"(pid|secant)_run_(\d+)\.csv", f)
    if not m: continue
    rows = list(csv.reader(open(f)))[1:]
    t = np.array([float(r[0]) for r in rows]); t -= t[0]
    pose = np.array([eval(r[1]) for r in rows]); v = np.array([[float(x) for x in r[4:]] for r in rows])
    A, T = np.degrees(v[:, 0::3]), np.degrees(v[:, 1::3])
    on = pose[:, 2] > 0; t_on = t[on][0]
    exp = on & (t >= t_on + 3) & (t <= t_on + 13)           # cosine phase (3 s move-in, 10 s cosine)
    e = (A - T)[exp][:, :5]
    C = np.degrees(v[:, 2::3])
    if np.ptp(A[:, 3]) < 1.0 or np.ptp(C[:, 3]) < 1.0:   # arm never moved or no commands: failed run
        print(f"  skipped {f}: actual J4 moved {np.ptp(A[:, 3]):.1f} deg, command moved {np.ptp(C[:, 3]):.1f} deg"); continue
    res.setdefault(m.group(1), []).append(np.sqrt((e ** 2).mean(0)).tolist() + [np.sqrt((e ** 2).mean())])
for c, r in res.items():
    r = np.array(r)
    print(f"Gazebo {c:6s} ({len(r)} runs): joint RMSE J1-J5 {r[:, :5].mean(0).round(2)} deg, all {r[:, 5].mean():.2f} "
          f"(runs {r[:, 5].min():.2f}-{r[:, 5].max():.2f})")
