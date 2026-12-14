#!/usr/bin/env python3
"""plot_filter_comparison.py OUTDIR : plots of the 2026-12-14 arm filter comparison.
Live: data/filter_comparison_20261214/logs/filters_live.csv (all filters side by side, 3 s encoder dropouts / 12 s).
Offline: results/fk_gyro_compare.txt (3 recorded sweeps, 1/3/5 s dropouts)."""
import os, re, sys
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.join(HERE, "..", "data", "filter_comparison_20261214")
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(BASE, "plots")
os.makedirs(OUT, exist_ok=True)

# reference categorical palette (light mode), fixed order: slot 1 blue, 2 orange, 3 aqua, 4 yellow
BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True})
# entity -> color (same everywhere): ArmKF blue, EKF orange, UKF aqua; "no gyro" = same hue, hatched
COL = {"armkf": BLUE, "ekf": ORANGE, "ukf": AQUA}

d = pd.read_csv(os.path.join(BASE, "logs", "filters_live.csv")).iloc[:-1]
t = d.t_s.values
E = d[[f"enc{j}" for j in range(1, 6)]].values
k = 20
mov = np.r_[np.zeros(k, bool), np.any(np.abs(E[k:] - E[:-k]) > 0.3, axis=1)]
drop = d["drop"].values == 1
tin = np.mod(t, 12.0) - 9.0
m = drop & mov
rms = lambda x: float(np.sqrt(np.nanmean(np.asarray(x) ** 2)))
live = {  # name: (columns prefix, entity, gyro)
    "ArmKF + gyro": ("armkf_drop", "armkf", True), "EKF + gyro": ("ekf_drop", "ekf", True),
    "UKF + gyro": ("ukf_drop", "ukf", True), "ArmKF, no gyro": ("armkfnogyro_drop", "armkf", False),
    "EKF, no gyro": ("ekfnogyro_drop", "ekf", False)}
err = {n: d[[f"{c}{j}" for j in range(1, 6)]].values - E for n, (c, _, _) in live.items()}


def bar(ax, x, h, entity, gyro, w):
    return ax.bar(x, h, w, color=COL[entity] if gyro else "white", edgecolor=COL[entity], linewidth=1.5,
                  hatch=None if gyro else "////", zorder=2)


# 1) live: 3 s dropout rms, with / without gyro
fig, ax = plt.subplots(figsize=(7, 4))
groups = [("ArmKF", "armkf", "ArmKF + gyro", "ArmKF, no gyro"), ("EKF", "ekf", "EKF + gyro", "EKF, no gyro"),
          ("UKF", "ukf", "UKF + gyro", None)]
for i, (lab, ent, g, ng) in enumerate(groups):
    v = rms(err[g][m]); bar(ax, i - 0.18, v, ent, True, 0.34); ax.text(i - 0.18, v + 0.01, f"{v:.3f}", ha="center", va="bottom", color=INK, fontsize=9)
    if ng:
        v = rms(err[ng][m]); bar(ax, i + 0.18, v, ent, False, 0.34); ax.text(i + 0.18, v + 0.01, f"{v:.3f}", ha="center", va="bottom", color=INK, fontsize=9)
    else:
        ax.text(i + 0.18, 0.03, "not run\n(= EKF)", ha="center", va="bottom", color=INK2, fontsize=8)
ax.set_xticks(range(3)); ax.set_xticklabels([g[0] for g in groups])
ax.set_ylabel("error during 3 s encoder dropout, rms [deg]")
ax.set_title("Live on the arm, all filters side by side (308 s, 24 dropouts)", color=INK, loc="left")
from matplotlib.patches import Patch
ax.legend(handles=[Patch(facecolor=INK2, edgecolor=INK2, label="with gyro speed"),
                   Patch(facecolor="white", edgecolor=INK2, hatch="////", label="without gyro")], frameon=False, loc="upper right")
ax.set_ylim(0, 1.15); ax.set_xlim(-0.6, 2.6)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "1_live_dropout_rms.png"), dpi=120); plt.close(fig)

# 2) live: error vs time into the dropout
fig, ax = plt.subplots(figsize=(7, 4))
edges = np.arange(0, 3.001, 0.25); ctr = 0.5 * (edges[1:] + edges[:-1])
for n, (c, ent, g) in live.items():
    if n == "UKF + gyro": continue  # identical to EKF + gyro
    y = [rms(err[n][m & (tin >= a) & (tin < b)]) for a, b in zip(edges[:-1], edges[1:])]
    ax.plot(ctr, y, color=COL[ent], lw=2, ls="-" if g else "--", marker="o", ms=5, label=n)
ax.set_xlabel("time since the encoders stopped [s]"); ax.set_ylabel("error while moving, rms [deg]")
ax.set_title("How the error grows during a live encoder dropout (UKF = EKF, not drawn)", color=INK, loc="left")
ax.legend(frameon=False, ncol=2); ax.set_ylim(bottom=0)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "2_live_error_vs_dropout_time.png"), dpi=120); plt.close(fig)

# 3) live: per joint, ArmKF + gyro vs EKF + gyro
fig, ax = plt.subplots(figsize=(7, 4))
x = np.arange(5)
for off, n, ent in ((-0.18, "ArmKF + gyro", "armkf"), (0.18, "EKF + gyro", "ekf")):
    v = np.sqrt(np.nanmean(err[n][m] ** 2, axis=0))
    ax.bar(x + off, v, 0.34, color=COL[ent], label=n, zorder=2)
ax.set_xticks(x); ax.set_xticklabels([f"J{j}" for j in range(1, 6)])
ax.set_ylabel("3 s dropout error, rms [deg]"); ax.legend(frameon=False)
ax.set_title("Live dropout error per joint", color=INK, loc="left")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "3_live_per_joint.png"), dpi=120); plt.close(fig)

# 4) one live dropout, J3 (largest motion inside a dropout)
starts = np.where(np.diff(drop.astype(int)) == 1)[0] + 1
best = max(starts, key=lambda s: np.ptp(E[s:s + 300, 2]))
sl = slice(best - 150, best + 450)
fig, ax = plt.subplots(figsize=(8, 4))
tt = t[sl] - t[best]
ax.axvspan(0, 3, color="#f2f2f2", zorder=0); ax.text(1.5, 1.0, "encoders hidden from the filters", transform=ax.get_xaxis_transform(), ha="center", va="top", color=INK2, fontsize=9)
j = int(np.argmax([np.ptp(E[best:best + 300, jj]) for jj in range(5)]))
ax.plot(tt, E[sl, j], color=INK, lw=2, label=f"J{j+1} encoder (truth for this test)")
ax.plot(tt, d[f"armkf_drop{j+1}"].values[sl], color=BLUE, lw=2, label="ArmKF + gyro")
ax.plot(tt, d[f"ekf_drop{j+1}"].values[sl], color=ORANGE, lw=2, label="EKF + gyro")
ax.plot(tt, d[f"ekfnogyro_drop{j+1}"].values[sl], color=ORANGE, lw=1.5, ls="--", label="EKF, no gyro")
ax.set_xlabel("time from dropout start [s]"); ax.set_ylabel(f"J{j+1} angle [deg]"); ax.legend(frameon=False, fontsize=8)
ax.set_title(f"One live dropout (t = {t[best]:.0f} s)", color=INK, loc="left")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "4_live_example_dropout.png"), dpi=120); plt.close(fig)

# 5) offline replay (3 recorded sweeps): 1 / 3 / 5 s dropouts
txt = open(os.path.join(BASE, "results", "fk_gyro_compare.txt")).read()
off = {}
for block in re.split(r"\n\n", txt):
    lines = block.strip().splitlines()
    if not lines or "outage" not in block: continue
    off[lines[0].strip()] = [float(re.search(r"rms ([\d.]+)", l).group(1)) for l in lines if "outage" in l]
order = [("ArmKF, no gyro", "armkf", False), ("ArmKF + gyro (current)", "armkf", True), ("EKF, no gyro", "ekf", False),
         ("EKF + gyro", "ekf", True), ("UKF + gyro", "ukf", True)]
fig, ax = plt.subplots(figsize=(8, 4))
w = 0.16
for i, (n, ent, g) in enumerate(order):
    xs = np.arange(3) + (i - 2) * w
    bar(ax, xs, off[n], ent, g, w * 0.9)
ax.set_xticks(range(3)); ax.set_xticklabels(["1 s dropout", "3 s dropout", "5 s dropout"])
ax.set_ylabel("error while moving, rms [deg]")
ax.legend(handles=[Patch(facecolor=COL[e] if g else "white", edgecolor=COL[e], hatch=None if g else "////", label=n.replace(" (current)", ""))
                   for n, e, g in order], frameon=False, fontsize=8, ncol=3, loc="upper left")
ax.set_ylim(0, 1.15)
ax.set_title("Offline replay of 3 recorded sweeps (same code as live)", color=INK, loc="left")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "5_offline_replay.png"), dpi=120); plt.close(fig)

# table for the README
rows = [(n, rms(err[n][m]), rms(err[n][m & (tin < 1)]), float(np.nanmax(np.abs(err[n][m])))) for n in live]
pd.DataFrame(rows, columns=["filter", "dropout_rms_3s", "dropout_rms_first_1s", "worst"]).to_csv(os.path.join(OUT, "live_summary.csv"), index=False)
print("wrote", OUT)
