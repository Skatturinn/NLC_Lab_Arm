#!/usr/bin/env python3
"""drift_floor_plots.py LOG OUTDIR : plots/summary for drift_floor_test (arm on the floor).
Phases: 0 Start, 1 quiet 300 s, 2 shake one joint (round=joint), 3 quiet, 4 shake all, 5 quiet.
Outputs 24_floor_drift.png (IMU - encoder over the whole run), 25_floor_shake.png (shake detail),
and drift_floor.txt (drift rates, step changes from each shake)."""
import sys, os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
d = pd.read_csv(log)
d = d[d.esp_ms > 0].reset_index(drop=True)
t = d.t.values
J = range(1, 6)
err = {j: d[f"imu{j}"].values - d[f"enc{j}"].values for j in J}
cols = ["#2a6fdb", "#e0782a", "#3a9a4a", "#c23b3b", "#7b52b8"]
ph = d.phase.values

def at(mask, j, n=200):
    """median IMU-encoder over the last n samples of a mask"""
    idx = np.where(mask)[0]
    return np.median(err[j][idx[-n:]]) if len(idx) else np.nan

lines = []
q = ph == 1
tq = t[q]
lines.append("Arm on floor. IMU - encoder [deg]; quiet drift slope by least squares over the 300 s quiet phase.")
lines.append(f"{'joint':>5} {'start':>7} {'end300s':>8} {'slope deg/min':>14} {'p2p quiet':>10} {'rms noise':>10}")
for j in J:
    e = err[j][q]
    a, b = np.polyfit(tq - tq[0], e, 1)
    res = e - (a * (tq - tq[0]) + b)
    lines.append(f"  J{j} {np.median(e[:200]):7.3f} {np.median(e[-200:]):8.3f} {a*60:14.4f} {np.ptp(e):10.3f} {res.std():10.4f}")

lines.append("")
lines.append("Step in IMU - encoder caused by each shake (median 3 s still after - median 3 s still before) [deg]")
lines.append("shake      " + "".join(f"{'J'+str(j):>8}" for j in J))
prev_end = np.where(ph == 1)[0][-1]
for r in range(1, 6):
    s = np.where((ph == 2) & (d["round"].values == r))[0]
    if not len(s): continue
    after = np.where((ph == 3) & (np.arange(len(ph)) > s[-1]))[0]
    before_val = [np.median(err[j][max(0, s[0]-300):s[0]]) for j in J]
    after_val = [np.median(err[j][after[200:500]]) if len(after) > 500 else np.nan for j in J]
    lines.append(f"J{r} jiggle  " + "".join(f"{a-b:8.3f}" for a, b in zip(after_val, before_val)))
s4 = np.where(ph == 4)[0]
if len(s4):
    a5 = np.where(ph == 5)[0]
    bv = [np.median(err[j][s4[0]-300:s4[0]]) for j in J]
    av = [np.median(err[j][a5[200:500]]) for j in J]
    lines.append("all jiggle  " + "".join(f"{a-b:8.3f}" for a, b in zip(av, bv)))
lines.append("")
lines.append("Final IMU - encoder at end vs start [deg]")
lines.append("            " + "".join(f"{at(np.ones(len(ph),bool), j)-np.median(err[j][q][:200]):8.3f}" for j in J))
lines.append("")
lines.append("Calibration bytes (sys/gyro/acc/mag) at end: " + ", ".join(
    f"{n}={int(d['cal_'+n].values[-1])>>6}/{(int(d['cal_'+n].values[-1])>>4)&3}/{(int(d['cal_'+n].values[-1])>>2)&3}/{int(d['cal_'+n].values[-1])&3}"
    for n in ["arm", "wrist", "base", "fore"]))
txt = "\n".join(lines)
open(os.path.join(out, "drift_floor.txt"), "w").write(txt + "\n")
print(txt)

# whole run
fig, ax = plt.subplots(2, 1, figsize=(14, 8), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
for j, c in zip(J, cols):
    ax[0].plot(t, err[j], color=c, lw=0.7, label=f"J{j}")
names = {1: "quiet", 2: "shake 1 joint", 3: "quiet", 4: "shake all", 5: "quiet"}
shade = {2: "#f3d9c4", 4: "#f0c0c0"}
for p, c in shade.items():
    m = ph == p
    edges = np.diff(np.r_[0, m.astype(int), 0])
    for a, b in zip(np.where(edges == 1)[0], np.where(edges == -1)[0]):
        for x in ax: x.axvspan(t[a], t[b-1], color=c, alpha=0.6, lw=0)
ax[0].set_ylabel("IMU - encoder [deg]")
ax[0].set_title("Arm on floor: IMU - encoder drift (shaded = arm-made shake)")
ax[0].legend(ncol=5, loc="upper left"); ax[0].grid(alpha=0.3)
for j, c in zip(J, cols):
    ax[1].plot(t, d[f"enc{j}"], color=c, lw=0.7)
ax[1].set_ylabel("encoder [deg]"); ax[1].set_xlabel("time [s]"); ax[1].grid(alpha=0.3)
fig.tight_layout(); fig.savefig(os.path.join(out, "24_floor_drift.png"), dpi=110)

# shake detail
fig, axs = plt.subplots(5, 1, figsize=(14, 12), sharex=False)
for r, a in zip(range(1, 6), axs):
    s = np.where((ph == 2) & (d["round"].values == r))[0]
    if not len(s): continue
    w = slice(max(0, s[0]-200), min(len(t), s[-1]+800))
    a.plot(t[w], d[f"enc{r}"].values[w], "k", lw=1, label=f"enc J{r}")
    a.plot(t[w], d[f"imu{r}"].values[w], color=cols[r-1], lw=1, label=f"IMU J{r}")
    a.plot(t[w], d[f"kf{r}"].values[w], "--", color="gray", lw=0.8, label="filter")
    a.set_ylabel("deg"); a.legend(loc="upper right", fontsize=8); a.grid(alpha=0.3)
axs[-1].set_xlabel("time [s]")
fig.suptitle("Each joint jiggled +-5 deg (speed 10)")
fig.tight_layout(); fig.savefig(os.path.join(out, "25_floor_shake.png"), dpi=110)
