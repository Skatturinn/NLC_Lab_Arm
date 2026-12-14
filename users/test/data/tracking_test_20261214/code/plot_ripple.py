#!/usr/bin/env python3
"""plot_ripple.py LOG OUTDIR : torque ripple / slow-motion analysis of slow_sweep.cpp logs.
For each joint, during the slow ramps (dir = +1 up, -1 down): error = angle - setpoint vs the setpoint angle,
for the encoder and for the EKF link angle. Ripple = what is left after removing each ramp's mean (the lag
offset). Spectrum over angle shows whether the ripple repeats with a fixed angular period."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
log, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
BLUE, ORANGE, INK, INK2, GREEN = "#257de0", "#f47230", "#1f1f1f", "#6b6b6b", "#008a17"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#e6e6e6", "axes.titlelocation": "left", "axes.titlesize": 9})
d = pd.read_csv(log)
joints = sorted(d.joint[d.dir != 0].unique())
lines = []
fig, axs = plt.subplots(len(joints), 2, figsize=(11, 2.4 * len(joints)), squeeze=False)
fig2, axs2 = plt.subplots(len(joints), 1, figsize=(8, 2.0 * len(joints)), squeeze=False)
for r, j in enumerate(joints):
    for c, (src, name) in enumerate((("enc", "encoder"), ("link", "EKF link angle"))):
        a = axs[r, c]
        for dr, col, lab in ((1, BLUE, "ramp up"), (-1, ORANGE, "ramp down")):
            s = d[(d.joint == j) & (d.dir == dr)]
            s = s[np.abs(s.set) < np.abs(s.set).max() - 2]          # skip the first / last 2 deg (start / stop)
            e = s[f"{src}{j}"] - s.set
            a.plot(s.set, e, color=col, lw=0.9, label=f"{lab}: mean {e.mean():+.2f}, ripple std {e.std():.2f} deg")
            if c == 0 or True:
                # ripple spectrum over angle (uniform 0.05 deg grid)
                g = np.arange(s.set.min(), s.set.max(), 0.05)
                o = np.argsort(s.set.values)
                ei = np.interp(g, s.set.values[o], (e - e.mean()).values[o])
                f = np.fft.rfftfreq(len(g), 0.05); A = 2 * np.abs(np.fft.rfft(ei * np.hanning(len(g)))) / (len(g) / 2)
                if src == "enc":
                    axs2[r, 0].plot(1 / f[1:], A[1:], color=col, lw=1, label=lab)
                    k = 1 + np.argmax(A[1:][1 / f[1:] < 20])
                    lines.append(f"J{j} {lab:9s} encoder: mean error {e.mean():+.2f}, ripple std {e.std():.3f}, p-p {np.ptp(e):.2f} deg; "
                                 f"largest periodic part {A[k]:.3f} deg at period {1 / f[k]:.2f} deg")
                else:
                    lines.append(f"J{j} {lab:9s} EKF link: mean error {e.mean():+.2f}, ripple std {e.std():.3f}, p-p {np.ptp(e):.2f} deg")
        a.axhline(0, color=GREEN, lw=1.2)
        a.set_title(f"J{j}: {name} - setpoint", color=INK)
        a.set_ylabel("error [deg]"); a.legend(frameon=False, fontsize=7)
    axs2[r, 0].set_xscale("log"); axs2[r, 0].set_ylabel(f"J{j} amplitude [deg]"); axs2[r, 0].set_xlim(0.2, 30)
    axs2[r, 0].legend(frameon=False, fontsize=7)
axs[-1, 0].set_xlabel("setpoint angle [deg]"); axs[-1, 1].set_xlabel("setpoint angle [deg]")
axs2[0, 0].set_title("Encoder error ripple: amplitude vs angular period (repeating every N deg)", color=INK)
axs2[-1, 0].set_xlabel("period [deg of joint rotation]")
fig.suptitle(f"Slow sweep at {np.abs(np.diff(d[d.dir != 0].set)).max() / np.diff(d.t).mean():.1f} deg/s: error vs setpoint angle", x=0.01, ha="left")
fig.tight_layout(); fig.savefig(os.path.join(out, "ripple_error_vs_angle.png"), dpi=110)
fig2.tight_layout(); fig2.savefig(os.path.join(out, "ripple_spectrum.png"), dpi=110)
open(os.path.join(out, "ripple_summary.txt"), "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
