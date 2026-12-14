#!/usr/bin/env python3
"""analyze_blind.py LOG OUTDIR : error analysis of the blind test (filters_live --blind 5: the test filters got
encoders only for the first 5 s; the encoders are the reference afterwards).
Writes plots and blind_analysis.txt / blind_rmse.csv to OUTDIR."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt

log, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
GREEN, BLUE, ORANGE, INK, INK2, GRID = "#008a17", "#257de0", "#f47230", "#1f1f1f", "#6b6b6b", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": GRID, "axes.axisbelow": True, "axes.edgecolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.titlesize": 10, "axes.titlelocation": "left"})

# myCobot 280 DH (same table as proposal RobotInterface.hpp: ca, sa, a, d, theta_offset)
LINKS = [(0, 1, 0, 0.13122, 0), (1, 0, -0.1104, 0, -np.pi / 2), (1, 0, -0.096, 0, 0),
         (0, 1, 0, 0.0634, -np.pi / 2), (0, -1, 0, 0.07505, np.pi / 2), (1, 0, 0, 0.0456, 0)]
def fk_mm(Q):  # Q: (n, 6) deg -> (n, 3) end-effector position [mm]
    n = len(Q); T = np.tile(np.eye(4), (n, 1, 1))
    for i, (ca, sa, a, d, off) in enumerate(LINKS):
        th = np.radians(Q[:, i]) + off; ct, st = np.cos(th), np.sin(th)
        A = np.zeros((n, 4, 4))
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = ct, -st * ca, st * sa, a * ct
        A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = st, ct * ca, -ct * sa, a * st
        A[:, 2, 1], A[:, 2, 2], A[:, 2, 3], A[:, 3, 3] = sa, ca, d, 1
        T = T @ A
    return T[:, :3, 3] * 1000

d = pd.read_csv(log).iloc[:-1]
t = d.t_s.values; blind = t > 5.0; tm = (t - 5.0) / 60.0
E6 = d[[f"enc{j}" for j in range(1, 7)]].values; E = E6[:, :5]
k = 20; mov = np.r_[np.zeros(k, bool), np.any(np.abs(E[k:] - E[:-k]) > 0.3, axis=1)]
F = {"EKF + gyro": ("ekf_drop", ORANGE, "-"), "EKF, no gyro": ("ekfnogyro_drop", ORANGE, "--"),
     "ArmKF + gyro": ("armkf_drop", BLUE, "-"), "ArmKF, no gyro": ("armkfnogyro_drop", BLUE, "--")}
A = {n: d[[f"{c}{j}" for j in range(1, 6)]].values for n, (c, _, _) in F.items()}
ERR = {n: A[n] - E for n in F}
pe = fk_mm(E6)
PE = {n: np.linalg.norm(fk_mm(np.c_[A[n], E6[:, 5]]) - pe, axis=1) for n in F}   # J6 from its encoder (no IMU)
rmse = lambda x: float(np.sqrt(np.mean(np.asarray(x) ** 2)))

# ---------------- tables ----------------
lines = [f"Blind test: {t[-1]:.0f} s, test filters had encoders only for the first 5 s; arm moving at speed 10.",
         f"Reference = encoders. Moving = an encoder changed > 0.3 deg within 0.2 s ({100*mov[blind].mean():.0f} % of the blind time).",
         "error = filter angle - encoder angle [deg]. RMSE = sqrt(mean(error^2)). drift = slope of a straight-line fit of error vs time.", ""]
rows = []
for n in F:
    e = ERR[n][blind]
    lines.append(f"== {n}")
    lines.append("  joint   RMSE   bias(mean)   std    p95|e|   max|e|   drift[deg/min]   RMSE moving  RMSE still")
    for j in range(5):
        ej = e[:, j]; slope = np.polyfit(tm[blind], ej, 1)[0]
        r = dict(filter=n, joint=f"J{j+1}", rmse=rmse(ej), bias=ej.mean(), std=ej.std(), p95=np.percentile(np.abs(ej), 95),
                 max=np.abs(ej).max(), drift_deg_per_min=slope, rmse_moving=rmse(ej[mov[blind]]), rmse_still=rmse(ej[~mov[blind]]))
        rows.append(r)
        lines.append(f"  J{j+1}    {r['rmse']:6.2f}   {r['bias']:+7.2f}    {r['std']:6.2f}  {r['p95']:6.2f}   {r['max']:6.2f}    {slope:+7.3f}          {r['rmse_moving']:6.2f}      {r['rmse_still']:6.2f}")
    pm = PE[n][blind]
    lines.append(f"  all 5 joints RMSE {rmse(e):.2f} deg | end effector position error: RMSE {rmse(pm):.1f} mm, median {np.median(pm):.1f}, p95 {np.percentile(pm,95):.1f}, max {pm.max():.1f} mm")
    lines.append("  RMSE per minute (all joints): " + "  ".join(f"{rmse(ERR[n][(tm>=a)&(tm<a+1)&blind]):.2f}" for a in range(5))
                 + "   | end effector mm per minute: " + "  ".join(f"{rmse(PE[n][(tm>=a)&(tm<a+1)&blind]):.1f}" for a in range(5)))
    lines.append("")
open(os.path.join(out, "blind_analysis.txt"), "w").write("\n".join(lines) + "\n")
pd.DataFrame(rows).round(3).to_csv(os.path.join(out, "blind_rmse.csv"), index=False)
print("\n".join(lines))

# ---------------- plots ----------------
# 6: overall RMSE over time (clearer axis)
fig, ax = plt.subplots(figsize=(8, 4.2))
edges = np.arange(0, tm[-1], 10 / 60)
for n, (c, col, ls) in F.items():
    y = [rmse(ERR[n][(tm >= a) & (tm < a + 10 / 60) & blind]) for a in edges]
    ax.plot(edges + 5 / 60, y, color=col, ls=ls, lw=2, label=n)
ax.set_xlabel("minutes since the filters lost the encoders")
ax.set_ylabel("RMSE of J1-J5 together [deg]\n(each point: one 10 s window)")
ax.set_title("No encoders after the first 5 s (arm moving at speed 10). Error = filter - encoder.", color=INK)
ax.legend(frameon=False); ax.set_ylim(bottom=0)
fig.tight_layout(); fig.savefig(os.path.join(out, "6_blind_rmse_vs_time.png"), dpi=120); plt.close(fig)

# 7: per-joint RMSE bars
fig, ax = plt.subplots(figsize=(8, 4))
x = np.arange(5); w = 0.2
for i, (n, (c, col, ls)) in enumerate(F.items()):
    v = [rmse(ERR[n][blind][:, j]) for j in range(5)]
    ax.bar(x + (i - 1.5) * w, v, w * 0.9, color=col if ls == "-" else "white", edgecolor=col, hatch=None if ls == "-" else "////", lw=1.5, label=n, zorder=2)
ax.set_xticks(x); ax.set_xticklabels([f"J{j}" for j in range(1, 6)]); ax.set_ylabel("RMSE over the 5 blind minutes [deg]")
ax.set_title("Per-joint RMSE with no encoders", color=INK); ax.legend(frameon=False, fontsize=8, ncol=2)
fig.tight_layout(); fig.savefig(os.path.join(out, "7_blind_rmse_per_joint.png"), dpi=120); plt.close(fig)

# 8: per joint: angles (encoder green) full run + zoom, and error
for j in range(5):
    fig, axs = plt.subplots(3, 1, figsize=(9, 8), gridspec_kw={"height_ratios": [2, 2, 1.3]})
    z = (t > t[-1] - 40)
    for a, sel, ttl in ((axs[0], slice(None), "whole run"), (axs[1], z, "zoom: last 40 s")):
        a.plot(t[sel] / 60 if ttl == "whole run" else t[sel], E[sel, j], color=GREEN, lw=2.2, label="encoder (reference)")
        for n in ("ArmKF + gyro", "EKF + gyro"):
            a.plot(t[sel] / 60 if ttl == "whole run" else t[sel], A[n][sel, j], color=F[n][1], lw=1.2, label=n)
        a.set_ylabel(f"J{j+1} angle [deg]"); a.set_title(f"J{j+1}: {ttl}", color=INK)
    axs[0].axvline(5 / 60, color=INK2, lw=1, ls=":"); axs[0].text(5 / 60, 1.0, " encoders hidden from here", transform=axs[0].get_xaxis_transform(), va="top", color=INK2, fontsize=8)
    axs[0].set_xlabel("time [min]"); axs[1].set_xlabel("time [s]"); axs[0].legend(frameon=False, fontsize=8, ncol=3)
    for n in ("ArmKF + gyro", "EKF + gyro"):
        axs[2].plot(t / 60, ERR[n][:, j], color=F[n][1], lw=1, label=f"{n}: RMSE {rmse(ERR[n][blind][:, j]):.2f} deg")
    axs[2].axhline(0, color=GREEN, lw=1.5); axs[2].set_ylabel("error [deg]\n(filter - encoder)"); axs[2].set_xlabel("time [min]")
    axs[2].legend(frameon=False, fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(out, f"8_blind_J{j+1}_angles.png"), dpi=110); plt.close(fig)

# 9: end-effector position error over time
fig, ax = plt.subplots(figsize=(8, 4))
for n, (c, col, ls) in F.items():
    y = [rmse(PE[n][(tm >= a) & (tm < a + 10 / 60) & blind]) for a in edges]
    ax.plot(edges + 5 / 60, y, color=col, ls=ls, lw=2, label=n)
ax.set_xlabel("minutes since the filters lost the encoders"); ax.set_ylabel("end-effector position error [mm]\n(RMSE per 10 s window)")
ax.set_title("End effector: forward kinematics of the filter vs of the encoders", color=INK)
ax.legend(frameon=False); ax.set_ylim(bottom=0)
fig.tight_layout(); fig.savefig(os.path.join(out, "9_blind_end_effector_mm.png"), dpi=120); plt.close(fig)

# 10: error distribution
fig, ax = plt.subplots(figsize=(8, 4))
bins = np.linspace(-20, 20, 161)
for n in ("ArmKF + gyro", "EKF + gyro"):
    ax.hist(ERR[n][blind].ravel(), bins=bins, histtype="step", lw=2, color=F[n][1], density=True, label=n)
ax.set_xlabel("error, all joints [deg]"); ax.set_ylabel("density"); ax.set_yscale("log")
ax.set_title("Distribution of joint errors during the 5 blind minutes", color=INK); ax.legend(frameon=False)
fig.tight_layout(); fig.savefig(os.path.join(out, "10_blind_error_histogram.png"), dpi=120); plt.close(fig)
for old in ("6_blind_error_vs_time.png", "7_blind_per_joint.png"):
    if os.path.exists(os.path.join(out, old)): os.remove(os.path.join(out, old))
