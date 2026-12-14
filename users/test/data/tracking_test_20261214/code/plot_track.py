#!/usr/bin/env python3
"""plot_track.py OUTDIR : sim vs arm, PID vs secant (logs/track_{sim,arm}_{pid,secant}.csv, run 1 of sim, run 2 of arm)."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
GREEN, BLUE, ORANGE, INK2 = "#008a17", "#257de0", "#f47230", "#6b6b6b"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": "#e6e6e6"})
L = {(s, c): pd.read_csv(f"logs/track_{s}_{c}.csv") for s in ("sim", "arm") for c in ("pid", "secant")}
L = {k: v[v.run == (1 if k[0] == "sim" else 2)] for k, v in L.items()}
rows = [("z [mm]", "z_target_mm", "z_link_mm")] + [(f"J{j} [deg]", f"set{j}", f"meas{j}") for j in (2, 3, 4, 5)]
fig, axs = plt.subplots(len(rows), 2, figsize=(11, 11), sharex=True)
for ci, c in enumerate(("pid", "secant")):
    for ri, (lab, s, m) in enumerate(rows):
        a = axs[ri, ci]
        a.plot(L["sim", c].t, L["sim", c][s], color=GREEN, lw=2.2, label="target / setpoint")
        a.plot(L["sim", c].t, L["sim", c][m], color=BLUE, lw=1.3, label="simulated arm")
        a.plot(L["arm", c].t, L["arm", c][m], color=ORANGE, lw=1.3, label="real arm (EKF link angle)")
        a.set_ylabel(lab)
        for x in (5, 15): a.axvline(x, color=INK2, lw=0.8, ls=":")
    axs[0, ci].set_title(f"{c.upper()}  (move-in 0-5 s, cosine 5-15 s, move-out 15-20 s)", loc="left")
    axs[-1, ci].set_xlabel("time [s]")
axs[0, 0].legend(frameon=False, fontsize=8)
fig.tight_layout(); fig.savefig(os.path.join(out, "track_sim_vs_arm.png"), dpi=110)
