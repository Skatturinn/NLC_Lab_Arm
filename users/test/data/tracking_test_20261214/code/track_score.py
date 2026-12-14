#!/usr/bin/env python3
"""track_score.py LOG... : tracking error of track_test logs (experiment phase = 2)."""
import sys, numpy as np, pandas as pd
for f in sys.argv[1:]:
    d = pd.read_csv(f)
    for run, r in d.groupby('run'):
        e = r[r.phase == 2]
        je = e[[f'meas{j}' for j in range(1, 6)]].values - e[[f'set{j}' for j in range(1, 6)]].values
        ze = e.z_link_mm - e.z_target_mm; zen = e.z_enc_mm - e.z_target_mm
        allp = r[r.phase.isin([1, 2, 3])]
        ja = allp[[f'meas{j}' for j in range(1, 6)]].values - allp[[f'set{j}' for j in range(1, 6)]].values
        print(f"{f} run {run}: experiment joint RMSE J1-J5 {np.sqrt((je**2).mean(0)).round(2)} deg | all {np.sqrt((je**2).mean()):.2f}"
              f" | z error RMSE {np.sqrt((ze**2).mean()):.2f} mm (enc {np.sqrt((zen**2).mean()):.2f}) max {np.abs(ze).max():.2f}"
              f" | whole run joint RMSE {np.sqrt((ja**2).mean()):.2f}")
