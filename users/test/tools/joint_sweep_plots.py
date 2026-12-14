#!/usr/bin/env python3
"""joint_sweep_plots.py LOG.csv OUTDIR - plots for build/joint_sweep_test (each joint 0 -> 30 -> 0).
Every reading is drawn at the time it was TAKEN, in ms:
  encoder : when GetAngles returned it (drawn as steps: the value holds until the next read)
  IMU     : ESP32 packet time on the Jetson clock (one dot per packet); "IMU -30 ms" is the same data moved
            back by the 30 ms BNO055 lag the filter assumes
  filter  : the Kalman filter estimate at each 10 ms log row
"""
import os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, outdir = sys.argv[1], sys.argv[2]
os.makedirs(outdir, exist_ok=True)
D = np.genfromtxt(log, delimiter=",", names=True)
T, joint = D["t_ms"], D["joint"].astype(int)
LAG = 30.0
txt = ["Joint sweep 0 -> 30 -> 0, speed 10", "joint  peak enc  peak IMU   IMU-enc rms moving (raw / -30ms)   IMU-enc at end   lag fit [ms]"]
fig_all, axs = plt.subplots(6, 2, figsize=(15, 20), gridspec_kw={"width_ratios": [3, 2]})
for j in range(1, 7):
    m = joint == j
    if not m.any():
        continue
    idx = np.where(m)[0]
    a, b = idx[0], idx[-1]
    t_start = T[a]
    # encoder samples: unique encoder read times
    et = D["enc_t_ms"][a:b + 1]; ev = D[f"enc{j}"][a:b + 1]
    ku = np.r_[True, np.diff(et) != 0]
    et, ev = et[ku] - t_start, ev[ku]
    kt, kv = T[a:b + 1] - t_start, D[f"kf{j}"][a:b + 1]
    ax, ax2 = axs[j - 1]
    ax.step(et, ev, where="post", color="#333333", lw=1.4, label="encoder (at read time)")
    ax.plot(kt, kv, color="#1b9e77", lw=1.0, label="filter (30% IMU)")
    if j <= 5:
        it = D["imu_t_ms"][a:b + 1]; iv = D[f"imu{j}"][a:b + 1]
        ku = np.r_[True, np.diff(D["esp_ms"][a:b + 1]) != 0]
        it, iv = it[ku] - t_start, iv[ku]
        ax.plot(it, iv, ".", ms=2.5, color="#d95f02", label="IMU (at ESP32 packet time)")
        ax.plot(it - LAG, iv, ".", ms=2.0, color="#7570b3", alpha=0.6, label=f"IMU moved back {LAG:.0f} ms")
        # IMU - encoder, encoder interpolated linearly at the IMU times (encoder is 20 Hz)
        e_at = np.interp(it, et, ev); e_at_lag = np.interp(it - LAG, et, ev)
        ax2.plot(it, iv - e_at, ".", ms=2.5, color="#d95f02", label="IMU - encoder")
        ax2.plot(it - LAG, iv - e_at_lag, ".", ms=2.0, color="#7570b3", alpha=0.6, label=f"IMU (-{LAG:.0f} ms) - encoder")
        ax2.axhline(0, color="k", lw=0.5)
        moving = np.abs(np.gradient(e_at, it)) > 0.005   # > 5 deg/s
        # best lag: shift that minimises the rms IMU - encoder while moving
        lags = np.arange(-20, 121, 5.0)
        rr = [np.sqrt(np.mean((iv[moving] - np.interp(it[moving] - L, et, ev)) ** 2)) for L in lags]
        best = lags[int(np.argmin(rr))]
        end = it > it[-1] - 1500
        txt.append(f"  J{j}   {ev.max():8.2f}  {iv.max():8.2f}      {np.sqrt(np.mean((iv - e_at)[moving]**2)):6.2f} / {np.sqrt(np.mean((iv - e_at_lag)[moving]**2)):6.2f}"
                   f"                  {np.mean((iv - e_at)[end]):7.2f}        {best:5.0f}")
        ax2.set_ylim(-3, 3)
        ax2.set_title(f"J{j}: IMU - encoder [deg] (best lag {best:.0f} ms)", fontsize=10)
        ax2.legend(fontsize=7, loc="upper right")
    else:
        ax2.text(0.5, 0.5, "J6 has no IMU", ha="center", va="center", transform=ax2.transAxes)
        txt.append(f"  J6   {ev.max():8.2f}       -")
    ax.set_title(f"J{j}: 0 -> 30 -> 0", fontsize=10)
    ax.set_ylabel("angle [deg]")
    for x in (ax, ax2): x.grid(alpha=0.3)
    if j == 1: ax.legend(fontsize=8, loc="upper right")
    if j == 6: ax.set_xlabel("time from the start of this joint's sweep [ms]"); ax2.set_xlabel("time [ms]")

    # one zoomed figure per joint: the start of the move
    if j <= 5:
        fz, az = plt.subplots(figsize=(11, 5))
        mv = np.where(np.abs(np.diff(ev)) > 0.05)[0]
        t_mv = et[mv[0]] if len(mv) else 0
        sel = lambda t: (t > t_mv - 400) & (t < t_mv + 1600)
        az.step(et[sel(et)], ev[sel(et)], where="post", color="#333333", lw=1.6, label="encoder (20 Hz, at read time)")
        az.plot(it[sel(it)], iv[sel(it)], "o", ms=3.5, color="#d95f02", label="IMU (50 Hz, at ESP32 packet time)")
        az.plot(it[sel(it)] - LAG, iv[sel(it)], "o", ms=2.5, color="#7570b3", alpha=0.6, label=f"IMU moved back {LAG:.0f} ms")
        az.plot(kt[sel(kt)], kv[sel(kt)], color="#1b9e77", lw=1.2, label="filter")
        az.set_xlabel("time [ms]"); az.set_ylabel("angle [deg]"); az.grid(alpha=0.3); az.legend(fontsize=8)
        az.set_title(f"J{j}: start of the 0 -> 30 move (zoom)")
        fz.tight_layout(); fz.savefig(os.path.join(outdir, f"21_zoom_J{j}.png"), dpi=95); plt.close(fz)
fig_all.tight_layout(); fig_all.savefig(os.path.join(outdir, "20_joint_sweep.png"), dpi=80); plt.close(fig_all)
open(os.path.join(outdir, "joint_sweep.txt"), "w").write("\n".join(txt) + "\n")
print("\n".join(txt)); print("charts in", outdir)
