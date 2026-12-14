#!/usr/bin/env python3
"""plot_blind.py LOG OUTDIR : filters with NO encoders after the first 5 s (filters_live --blind 5)."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
log, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
BLUE, ORANGE, INK, INK2, GRID = "#257de0", "#f47230", "#1f1f1f", "#6b6b6b", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": GRID, "axes.axisbelow": True, "axes.edgecolor": INK2, "xtick.color": INK2, "ytick.color": INK2})
d = pd.read_csv(log).iloc[:-1]; t = d.t_s.values
E = d[[f"enc{j}" for j in range(1, 6)]].values
F = {"ArmKF + gyro": ("armkf_drop", BLUE, "-"), "ArmKF, no gyro": ("armkfnogyro_drop", BLUE, "--"),
     "EKF + gyro": ("ekf_drop", ORANGE, "-"), "EKF, no gyro": ("ekfnogyro_drop", ORANGE, "--")}
fig, ax = plt.subplots(figsize=(8, 4))
edges = np.arange(5, t[-1], 10)
for n, (c, col, ls) in F.items():
    D = d[[f"{c}{j}" for j in range(1, 6)]].values - E
    y = [np.sqrt(np.mean(D[(t >= a) & (t < a + 10)] ** 2)) for a in edges]
    ax.plot((edges + 5) / 60, y, color=col, ls=ls, lw=2, label=n)
ax.set_xlabel("time without encoders [min]"); ax.set_ylabel("joint angle error J1-J5, rms over 10 s [deg]")
ax.set_title("No encoders after the first 5 s: arm moving at speed 10 for 5 min (UKF = EKF)", color=INK, loc="left", fontsize=10)
ax.legend(frameon=False); ax.set_ylim(bottom=0)
fig.tight_layout(); fig.savefig(os.path.join(out, "6_blind_error_vs_time.png"), dpi=120); plt.close(fig)
fig, axs = plt.subplots(5, 1, figsize=(8, 10), sharex=True)
for j in range(5):
    a = axs[j]
    for n in ("ArmKF + gyro", "EKF + gyro"):
        c, col, ls = F[n]
        a.plot(t / 60, d[f"{c}{j+1}"].values - E[:, j], color=col, lw=1.2, label=n)
    a.axhline(0, color=INK2, lw=0.8); a.set_ylabel(f"J{j+1} error [deg]")
axs[0].legend(frameon=False, ncol=2, fontsize=8); axs[-1].set_xlabel("time [min] (encoders hidden after 5 s)")
axs[0].set_title("Per-joint error with no encoders", color=INK, loc="left", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(out, "7_blind_per_joint.png"), dpi=120); plt.close(fig)
print("ok")
