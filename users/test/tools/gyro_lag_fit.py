#!/usr/bin/env python3
"""gyro_lag_fit.py LOG OUTDIR : does the BNO055 gyro lead the fused quaternion? (log from gyro_sweep)

Joint speeds from the gyros (deg/s): each gyro rate is turned into the base frame with that IMU's orientation
(encoder link rotation * measured mounting), then
  J1 = (w_arm - w_base) . Z        J2 = (w_arm - w_base) . a2       J3 = (w_fore - w_arm) . a2
  J4 = (w_wrist - w_fore) . a2     J5 = (w_wrist - w_fore) . a5
with a2 = J2's axis (-Y turned by J1) and a5 = J5's axis (link Z after J4), from the encoder angles.
Delay: same method as imu_lag_fit.py. The angle change over 100 ms from the gyro (rate integrated) and from the
IMU quaternion joint angle are compared with the encoder change over 100 ms, shifted by L; RMSE vs L, minimum,
bootstrap 95% CI over moves, and the gain k (gyro scale vs encoder).
"""
import sys, os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(__file__))
from mount_fit import mul, conj, rot, axang, Z, mY
from mount_compare import MEASURED, nq

log, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
d = pd.read_csv(log)
d = d[(d.phase >= 1) & (d.esp_ms > 0)]
pk = d.drop_duplicates("esp_ms").reset_index(drop=True)            # one row per IMU packet
ti = pk.imu_t_ms.values / 1000.0
N = ["base", "arm", "fore", "wrist"]
from mount_fit import links
Lk = links(np.column_stack([pk[f"enc{j}"].values for j in range(1, 7)]))
w = {}
for n in N:
    # sensor -> base frame from the ENCODER link rotation (what the filter would use: its own state), not the IMU's
    # own heading: an NDOF heading snap (the forearm jumped 42 deg in this run) would rotate the gyro off the axes.
    S = mul(Lk[n], np.repeat(nq(MEASURED[n]), len(pk), 0))
    g = np.column_stack([pk[f"gyro_{n}_{c}"].values for c in "xyz"])
    w[n] = rot(S, g)
e = np.column_stack([pk[f"enc{j}"].values for j in range(1, 6)])
a2 = rot(axang(Z, e[:, 0]), np.tile(mY, (len(pk), 1)))
fore = mul(mul(axang(Z, e[:, 0]), axang(mY, e[:, 1])), axang(mY, e[:, 2]))
a5 = rot(mul(fore, axang(mY, e[:, 3])), np.tile(Z, (len(pk), 1)))
dot = lambda a, b: np.sum(a * b, axis=1)
rate = np.column_stack([dot(w["arm"] - w["base"], np.tile(Z, (len(pk), 1))), dot(w["arm"] - w["base"], a2),
                        dot(w["fore"] - w["arm"], a2), dot(w["wrist"] - w["fore"], a2), dot(w["wrist"] - w["fore"], a5)])
# J2/J3/J4 turn about -Y: a positive joint angle is a rotation about a2 = -Y, matching the sign above.
dt = np.r_[0, np.diff(ti)]
gyro_ang = np.cumsum(rate * dt[:, None], axis=0)                   # integrated (drifts, fine over 100 ms)
imu_ang = np.column_stack([pk[f"imu{j}"].values for j in range(1, 6)])
# encoder readings with their own read time
de = d.drop_duplicates("enc_t_ms")
te = de.enc_t_ms.values / 1000.0
E = np.column_stack([de[f"enc{j}"].values for j in range(1, 6)])
joint, speed = pk.joint.values, pk.speed.values

W = 0.1
LAGS = np.arange(-0.05, 0.1505, 0.001)


def moves(j):
    """packet index windows: each move of joint j (+-0.3 s), from encoder motion"""
    m = (joint == j + 1)
    ee = np.interp(ti, te, E[:, j])
    mov = np.zeros(len(ti), bool); mov[5:] = np.abs(ee[5:] - ee[:-5]) > 0.2
    mov &= m
    out = []; i = 0
    while i < len(mov):
        if mov[i]:
            s = i
            while i < len(mov) and mov[i]: i += 1
            out.append((max(0, s - 15), min(len(ti), i + 15)))
        i += 1
    return out


def sq_terms(sig, j, mv, L):
    s_now = sig[:, j]; s_old = np.interp(ti - W, ti, sig[:, j])
    ds = s_now - s_old
    de_ = np.interp(ti - L, te, E[:, j]) - np.interp(ti - L - W, te, E[:, j])
    return ds, de_


def fit(sig, j):
    mv = moves(j)
    if not mv: return None
    idx = [np.arange(a, b) for a, b in mv]
    curves = []
    for L in LAGS:
        ds, dee = sq_terms(sig, j, mv, L)
        curves.append([np.sum((ds[ix] - dee[ix])**2) for ix in idx])
    C = np.array(curves)                                          # lags x moves
    n = np.array([len(ix) for ix in idx])
    rmse = np.sqrt(C.sum(1) / n.sum())
    b = np.argmin(rmse)
    best = LAGS[b]
    if 0 < b < len(LAGS) - 1:
        y0, y1, y2 = rmse[b-1:b+2]; den = y0 - 2*y1 + y2
        if den > 0: best = LAGS[b] + 0.5 * (y0 - y2) / den * (LAGS[1] - LAGS[0])
    rng = np.random.default_rng(0); bs = []
    for _ in range(500):
        k = rng.integers(0, len(idx), len(idx))
        r = np.sqrt(C[:, k].sum(1) / n[k].sum()); bs.append(LAGS[np.argmin(r)])
    ds, dee = sq_terms(sig, j, mv, best); allix = np.concatenate(idx)
    k = np.sum(ds[allix] * dee[allix]) / np.sum(dee[allix]**2)
    return dict(best=best * 1000, lo=np.percentile(bs, 2.5) * 1000, hi=np.percentile(bs, 97.5) * 1000,
                rmse=rmse[b], r0=rmse[np.argmin(np.abs(LAGS))], k=k, curve=rmse, moves=len(idx))


lines = ["Delay vs the encoders (encoder stamped when GetAngles returned), 100 ms angle change, RMSE vs lag.",
         f"{'joint':>5} {'signal':>10} {'moves':>5} {'best ms':>8} {'95% CI ms':>16} {'RMSE best':>10} {'at 0 ms':>8} {'gain k':>7}"]
res = {}
for j in range(5):
    for name, sig in (("gyro", gyro_ang), ("quaternion", imu_ang)):
        r = fit(sig, j)
        if r is None: continue
        res[(j, name)] = r
        lines.append(f"   J{j+1} {name:>10} {r['moves']:5d} {r['best']:8.1f}   [{r['lo']:6.1f},{r['hi']:6.1f}] {r['rmse']:10.3f} {r['r0']:8.3f} {r['k']:7.3f}")
# noise at rest
still = np.ones(len(ti), bool)
ee = np.column_stack([np.interp(ti, te, E[:, j]) for j in range(5)])
for j in range(5):
    still[5:] &= np.abs(ee[5:, j] - ee[:-5, j]) < 0.05
lines.append("")
lines.append("Gyro joint speed at rest (arm still): mean (bias) and std [deg/s]: " +
             "  ".join(f"J{j+1} {rate[still, j].mean():+.3f}/{rate[still, j].std():.3f}" for j in range(5)))
lines.append("Raw gyro per IMU at rest, std [deg/s]: " + "  ".join(f"{n} {np.linalg.norm(w[n][still].std(0)):.3f}" for n in N))
txt = "\n".join(lines); print(txt)
open(os.path.join(out, "gyro_lag.txt"), "w").write(txt + "\n")

fig, ax = plt.subplots(1, 5, figsize=(20, 4), sharey=False)
for j in range(5):
    for name, c in (("gyro", "#c23b3b"), ("quaternion", "#2a6fdb")):
        if (j, name) in res:
            r = res[(j, name)]
            ax[j].plot(LAGS * 1000, r["curve"], color=c, label=f"{name}: {r['best']:.0f} ms")
            ax[j].axvline(r["best"], color=c, ls=":")
    ax[j].set_title(f"J{j+1}"); ax[j].set_xlabel("assumed delay [ms]"); ax[j].grid(alpha=0.3); ax[j].legend(fontsize=8)
ax[0].set_ylabel("RMSE of 100 ms angle change [deg]")
fig.suptitle("Delay behind the encoders: gyro vs fused quaternion (lower minimum to the left = less lag)")
fig.tight_layout(); fig.savefig(os.path.join(out, "29_gyro_vs_quat_delay.png"), dpi=110)

# example trace: one J2 move, speeds
j = 1; mv = moves(j)
if mv:
    a, b = mv[len(mv) // 2]
    fig, ax = plt.subplots(figsize=(12, 4))
    enc_rate = np.gradient(E[:, j], te)
    ax.plot((te - ti[a]) * 1000, enc_rate, "k.-", lw=0.8, ms=3, label="encoder (finite difference)")
    qr = np.gradient(imu_ang[:, j], ti)
    ax.plot((ti - ti[a]) * 1000, qr, color="#2a6fdb", lw=1, label="quaternion angle (finite difference)")
    ax.plot((ti - ti[a]) * 1000, rate[:, j], color="#c23b3b", lw=1.2, label="gyro")
    ax.set_xlim(0, (ti[b - 1] - ti[a]) * 1000); ax.set_xlabel("time [ms]"); ax.set_ylabel("J2 speed [deg/s]")
    ax.legend(); ax.grid(alpha=0.3); ax.set_title("One J2 move: speed from each sensor")
    fig.tight_layout(); fig.savefig(os.path.join(out, "30_gyro_example_J2.png"), dpi=110)
