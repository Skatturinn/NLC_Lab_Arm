#!/usr/bin/env python3
"""plot_base_estimate.py OUTDIR : plots logs/base_estimate.csv (base_estimate.cpp replay of base_cycles.csv)."""
import sys, os, numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
GREEN, BLUE, ORANGE, INK2 = "#008a17", "#257de0", "#f47230", "#6b6b6b"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#e6e6e6", "axes.titlelocation": "left", "axes.titlesize": 9})
d = pd.read_csv("logs/base_estimate.csv")
fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
def shade(a):
    s = d.still.values; t = d.t.values; st = None
    for k in range(len(s)):
        if s[k] and st is None: st = t[k]
        if (not s[k] or k == len(s) - 1) and st is not None: a.axvspan(st, t[k], color="#f2f2f2", lw=0); st = None
for a in ax: shade(a)
ax[0].plot(d.t, d.pos_wheel * 1000, color=GREEN, lw=2.2, label="wheel encoders (back wheels)")
ax[0].plot(d.t, d.f_x * 1000, color=ORANGE, lw=1.2, label="fused: IMU + wheels + stops")
ax[0].plot(d.t, d.iz_x * 1000, color=BLUE, lw=1.2, label="IMU + stops only (wheels hidden while moving)")
ax[0].set_ylabel("forward position [mm]"); ax[0].legend(frameon=False, fontsize=8, loc="upper right")
ax[0].set_title("Cart driven 1 wheel turn (479 mm) forward and back, 6 times, 12 % PWM. Grey = standing still.")
ax[1].plot(d.t, d.v_wheel, color=GREEN, lw=1.8, label="wheel speed")
ax[1].plot(d.t, d.f_v, color=ORANGE, lw=1.2, label="fused")
ax[1].plot(d.t, d.iz_v, color=BLUE, lw=1, label="IMU + stops only")
ax[1].set_ylabel("forward speed [m/s]"); ax[1].legend(frameon=False, fontsize=8, loc="upper right")
ax[2].plot(d.t, d.a_meas, color=INK2, lw=0.8, label="IMU forward accel, raw (-z)")
ax[2].plot(d.t, d.f_a, color=ORANGE, lw=1.2, label="fused: bias removed")
ax[2].set_ylabel("forward accel [m/s²]"); ax[2].legend(frameon=False, fontsize=8, loc="upper right")
ax[3].plot(d.t, d.f_psi_deg, color=ORANGE, lw=1.4, label="heading (gyro about +y = up, bias learned at stops)")
ax[3].plot(d.t, d.f_y * 1000, color=BLUE, lw=1.2, label="sideways position [mm]")
ax[3].set_ylabel("heading [deg] / sideways [mm]"); ax[3].legend(frameon=False, fontsize=8, loc="upper right")
ax[4].plot(d.t, d.f_ba, color=ORANGE, lw=1.4, label="accel bias [m/s²]")
ax[4].plot(d.t, d.f_bg_dps, color=BLUE, lw=1.4, label="gyro bias [deg/s]")
ax[4].set_ylabel("learned biases"); ax[4].set_xlabel("time [s]"); ax[4].legend(frameon=False, fontsize=8, loc="upper right")
fig.tight_layout(); fig.savefig(os.path.join(out, "base_estimate.png"), dpi=110)
