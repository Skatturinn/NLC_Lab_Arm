#!/usr/bin/env python3
"""drift_shake_plots.py LOG.csv OUTDIR - analysis of build/drift_shake_test.
Phases: 0 Start(), 1 quiet, 2 TAP on the table, 3 quiet, 4 moving, 5 still at home after a round.
Prints and plots:
  drift : IMU joint angle - encoder over the whole run (quiet at home, then after each round trip)
  shake : during quiet vs tap, how much each IMU accelerates, how much the IMU joint angles, the encoders
          and the filter speed move.
"""
import os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, outdir = sys.argv[1], sys.argv[2]
os.makedirs(outdir, exist_ok=True)
D = np.genfromtxt(log, delimiter=",", names=True)
t, ph, rnd = D["t"], D["phase"].astype(int), D["round"].astype(int)
enc = np.stack([D[f"enc{j}"] for j in range(1, 7)], 1)
kf = np.stack([D[f"kf{j}"] for j in range(1, 7)], 1)
vel = np.stack([D[f"vel{j}"] for j in range(1, 7)], 1)
imu = np.stack([D[f"imu{j}"] for j in range(1, 6)], 1)
off = np.stack([D[f"off{j}"] for j in range(1, 6)], 1)
esp = D["esp_ms"]
NAMES = ["arm", "wrist", "base", "fore"]
acc = {n: np.stack([D[f"ax_{n}"], D[f"ay_{n}"], D[f"az_{n}"]], 1) for n in NAMES}
err = imu - enc[:, :5]
txt = []

# ---------------- drift ----------------
t0 = t[ph == 1][0]
txt.append("DRIFT: IMU joint angle - encoder [deg], mean over each window (J1..J5)")
def win(mask, label):
    m = err[mask].mean(0)
    txt.append(f"  {label:34s}" + "".join(f"{v:8.2f}" for v in m) + f"   | mean |.| {np.abs(m).mean():.2f}")
    return m
q1 = ph == 1
win(q1 & (t < t0 + 5), "right after tare (first 5 s quiet)")
win(q1 & (t > t[q1][-1] - 5), "after 60 s quiet")
win((ph == 3) & (t > t[ph == 3][-1] - 5), "after tap + quiet (2.5 min)")
home_rows = []
for r in range(1, 6):
    m = (ph == 5) & (rnd == r)
    if m.any():
        home_rows.append(win(m & (t > t[m][-1] - 5), f"home after round trip {r}"))
# drift rate while still and quiet: slope of a line fitted per joint over phase 1
sl = [np.polyfit(t[q1] - t0, err[q1, j], 1)[0] * 60 for j in range(5)]
txt.append("  drift rate in the 60 s quiet [deg/min]" + "".join(f"{v:8.3f}" for v in sl))
txt.append("  learned IMU offset at the end      " + "".join(f"{v:8.2f}" for v in off[-1]))

# ---------------- shake ----------------
def per_packet(mask):
    """IMU joint angles at new packets only, with ESP32 time."""
    idx = np.where(mask)[0]
    keep = idx[np.r_[True, np.diff(esp[idx]) != 0]]
    return esp[keep] / 1000.0, imu[keep]

def hp(x, n=25):     # remove slow drift: subtract a 0.5 s moving average (n samples)
    k = np.ones(n) / n
    return x - np.array([np.convolve(c, k, mode="same") for c in x.T]).T

txt.append("")
txt.append("SHAKE: quiet (phase 1) vs TAP (phase 2) vs quiet again (phase 3)")
txt.append("  linear acceleration std [m/s^2], magnitude      arm   wrist    base    fore")
for p, name in [(1, "quiet"), (2, "TAP"), (3, "quiet again")]:
    m = ph == p
    s = [np.linalg.norm(acc[n][m] - acc[n][m].mean(0), axis=1).std() for n in NAMES]
    txt.append(f"    {name:12s}                                " + "".join(f"{v:8.3f}" for v in s))
txt.append("  joint wobble (0.5 s high-pass) rms [deg]           J1      J2      J3      J4      J5")
for p, name in [(1, "quiet"), (2, "TAP"), (3, "quiet again")]:
    m = ph == p
    _, a = per_packet(m)
    e = enc[m, :5]
    txt.append(f"    {name:12s} IMU    " + "".join(f"{v:8.3f}" for v in np.sqrt((hp(a)[25:-25] ** 2).mean(0))))
    txt.append(f"    {name:12s} encoder" + "".join(f"{v:8.3f}" for v in np.sqrt((hp(e, 50)[50:-50] ** 2).mean(0))))
txt.append("  speed while still, rms [deg/s]                     J1      J2      J3      J4      J5")
for p, name in [(1, "quiet"), (2, "TAP"), (3, "quiet again")]:
    m = ph == p
    ts, a = per_packet(m)
    v_imu = np.diff(a, axis=0) / np.diff(ts)[:, None]
    txt.append(f"    {name:12s} IMU packet-to-packet" + "".join(f"{v:8.2f}" for v in np.sqrt((v_imu ** 2).mean(0))))
    txt.append(f"    {name:12s} filter (30% IMU)    " + "".join(f"{v:8.2f}" for v in np.sqrt((vel[m, :5] ** 2).mean(0))))
open(os.path.join(outdir, "drift_shake.txt"), "w").write("\n".join(txt) + "\n")
print("\n".join(txt))

# ---------------- charts ----------------
C = ["#1b9e77", "#d95f02", "#7570b3", "#e7298a", "#66a61e"]
def shade(ax):
    for p, col, lab in [(2, "#fdd0a2", "tapping"), (4, "#e0e0e0", "moving")]:
        m = ph == p
        edges = np.flatnonzero(np.diff(np.r_[0, m.astype(int), 0]))
        for i, (a, b) in enumerate(zip(edges[::2], edges[1::2] - 1)):
            ax.axvspan(t[a] - t0, t[b] - t0, color=col, lw=0, label=lab if i == 0 else None)

fig, ax = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
sel = ph >= 1
for j in range(5):
    ax[0].plot(t[sel] - t0, err[sel, j], color=C[j], lw=0.8, label=f"J{j+1}")
    ax[1].plot(t[sel] - t0, off[sel, j], color=C[j], lw=1.2, label=f"J{j+1}")
for a in ax: shade(a); a.axhline(0, color="k", lw=0.5); a.grid(alpha=0.3)
ax[0].set_ylim(-4, 4)
ax[0].set_title("Raw IMU joint angle - encoder [deg] (tared at t<0). Spikes while moving are the IMU's ~30 ms lag")
ax[1].set_title("Offset the filter learned [deg] (follows the slow part of the line above)")
ax[1].set_xlabel("time since end of Start() [s]")
ax[0].legend(ncol=7, fontsize=8, loc="upper left")
fig.tight_layout(); fig.savefig(os.path.join(outdir, "17_drift.png"), dpi=95); plt.close(fig)

# home-only: IMU - encoder at home after each round trip
if home_rows:
    H = np.array(home_rows)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    base = err[q1 & (t < t0 + 5)].mean(0)
    xs = np.arange(len(H) + 1)
    for j in range(5):
        ax.plot(xs, np.r_[base[j], H[:, j]], "o-", color=C[j], label=f"J{j+1}")
    ax.axhline(0, color="k", lw=0.5); ax.grid(alpha=0.3)
    ax.set_xticks(xs, ["after tare"] + [f"trip {r}" for r in range(1, len(H) + 1)])
    ax.set_ylabel("IMU - encoder at home [deg]"); ax.legend(ncol=5, fontsize=8)
    ax.set_title("Same pose (home), arm still: does the IMU still read what it read at the tare?")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "18_home_after_trips.png"), dpi=95); plt.close(fig)

# shake: 20 s around the start and end of tapping
for edge, name in [(t[ph == 2][0], "start"), (t[ph == 2][-1], "end")]:
    m = (t > edge - 10) & (t < edge + 10)
    fig, ax = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    for k, n in enumerate(NAMES):
        ax[0].plot(t[m] - edge, np.linalg.norm(acc[n][m], axis=1), lw=0.7, label=n.upper())
    ax[0].set_title("Linear acceleration magnitude of each IMU [m/s^2]"); ax[0].legend(ncol=4, fontsize=8)
    for j in range(5):
        ax[1].plot(t[m] - edge, imu[m, j] - imu[m, j].mean(), color=C[j], lw=0.8, label=f"J{j+1}")
        ax[2].plot(t[m] - edge, enc[m, j] - enc[m, j].mean(), color=C[j], lw=0.8)
        ax[3].plot(t[m] - edge, vel[m, j], color=C[j], lw=0.8)
    ax[1].set_title("IMU joint angle, mean removed [deg]"); ax[1].legend(ncol=5, fontsize=8)
    ax[2].set_title("Encoder angle, mean removed [deg]")
    ax[3].set_title("Filter speed (30% IMU) [deg/s]")
    ax[2].set_ylim(ax[1].get_ylim())
    for a in ax: a.axvline(0, color="k", ls="--", lw=0.8); a.grid(alpha=0.3)
    ax[3].set_xlabel(f"time from the {name} of tapping [s]")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, f"19_shake_{name}.png"), dpi=90); plt.close(fig)
print("charts in", outdir)
