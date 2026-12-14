#!/usr/bin/env python3
"""raw_lag_fit.py LOG OUTDIR : delay of RAW BNO055 data (ACCGYRO mode, no onboard fusion) behind the encoders.
Log from gyro_sweep with the RAW_MODE firmware: acc_<n>_<c> = raw accelerometer incl. gravity [m/s^2],
gyro_<n>_<c> = raw gyro [deg/s].

Per joint, without any fusion and without the mounting calibration:
  axis   = the chip-frame rotation axis of that joint, from the gyro during its moves (principal direction)
  gyro   = gyro . axis, integrated (bias removed from the still samples before each move)
  accel  = angle of gravity about that axis (tilt joints only: J2 from ARM, J3 = FOREARM - ARM, J4 = WRIST - FOREARM;
           J1 and J5 turn about vertical at these poses, so gravity can't see them)
Delay: as imu_lag_fit.py / gyro_lag_fit.py: the 100 ms angle change vs the encoder change shifted by L, RMSE vs L.
"""
import sys, os
import numpy as np
import pandas as pd

log, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
d = pd.read_csv(log)
d = d[(d.phase >= 1) & (d.esp_ms > 0)]
pk = d.drop_duplicates("esp_ms").reset_index(drop=True)
ti = pk.imu_t_ms.values / 1000.0
de = d.drop_duplicates("enc_t_ms")
te = de.enc_t_ms.values / 1000.0
E = np.column_stack([de[f"enc{j}"].values for j in range(1, 6)])
joint = pk.joint.values
G = {n: np.column_stack([pk[f"gyro_{n}_{c}"].values for c in "xyz"]) for n in ["arm", "wrist", "base", "fore"]}
A = {n: np.column_stack([pk[f"acc_{n}_{c}"].values for c in "xyz"]) for n in ["arm", "wrist", "base", "fore"]}
ee = np.column_stack([np.interp(ti, te, E[:, j]) for j in range(5)])
erate = np.column_stack([np.gradient(ee[:, j], ti) for j in range(5)])
dt = np.r_[0, np.diff(ti)]
W = 0.1
LAGS = np.arange(-0.05, 0.1505, 0.001)


def moves(j):
    mov = np.zeros(len(ti), bool); mov[5:] = np.abs(ee[5:, j] - ee[:-5, j]) > 0.2
    mov &= joint == j + 1
    res, i = [], 0
    while i < len(mov):
        if mov[i]:
            s = i
            while i < len(mov) and mov[i]: i += 1
            res.append((max(0, s - 15), min(len(ti), i + 15)))
        i += 1
    return res


def axis_of(n, j):
    """chip-frame axis of joint j for chip n, sign so that gyro.axis follows the encoder rate"""
    m = (joint == j + 1) & (np.abs(erate[:, j]) > 5)
    g = G[n][m]
    w, v = np.linalg.eigh(g.T @ g)
    a = v[:, -1]
    if np.sum((g @ a) * erate[m, j]) < 0: a = -a
    return a


def gyro_angle(n, j, a):
    """integrated gyro about a, with the bias taken from still samples"""
    r = G[n] @ a
    still = np.all(np.abs(erate) < 0.2, axis=1)
    r = r - np.median(r[still])
    return np.cumsum(r * dt)


def tilt_angle(n, a):
    """angle of measured gravity about axis a [deg], continuous"""
    acc = A[n]
    p = acc - np.outer(acc @ a, a)                  # component perpendicular to the axis
    e1 = p[0] / np.linalg.norm(p[0]); e2 = np.cross(a, e1)
    ang = np.degrees(np.unwrap(np.arctan2(p @ e2, p @ e1)))
    return -ang                                      # gravity turns opposite to the chip


def fit(sig, j):
    mv = moves(j)
    if not mv: return None
    idx = [np.arange(a, b) for a, b in mv]
    s_old = np.interp(ti - W, ti, sig); ds = sig - s_old
    C = []
    for L in LAGS:
        dee = np.interp(ti - L, te, E[:, j]) - np.interp(ti - L - W, te, E[:, j])
        C.append([np.sum((ds[ix] - dee[ix])**2) for ix in idx])
    C = np.array(C); n = np.array([len(ix) for ix in idx])
    rmse = np.sqrt(C.sum(1) / n.sum()); b = np.argmin(rmse); best = LAGS[b]
    if 0 < b < len(LAGS) - 1:
        y0, y1, y2 = rmse[b-1:b+2]; den = y0 - 2*y1 + y2
        if den > 0: best = LAGS[b] + 0.5 * (y0 - y2) / den * (LAGS[1] - LAGS[0])
    rng = np.random.default_rng(0); bs = []
    for _ in range(500):
        k = rng.integers(0, len(idx), len(idx))
        bs.append(LAGS[np.argmin(np.sqrt(C[:, k].sum(1) / n[k].sum()))])
    allix = np.concatenate(idx)
    dee = np.interp(ti - best, te, E[:, j]) - np.interp(ti - best - W, te, E[:, j])
    k = np.sum(ds[allix] * dee[allix]) / np.sum(dee[allix]**2)
    return best * 1000, np.percentile(bs, 2.5) * 1000, np.percentile(bs, 97.5) * 1000, rmse[b], k, len(idx)


chip_of = {0: ("arm", "base"), 1: ("arm", "base"), 2: ("fore", "arm"), 3: ("wrist", "fore"), 4: ("wrist", "fore")}
lines = ["RAW BNO055 (ACCGYRO, gyro 32 Hz / accel 62.5 Hz filters) delay behind the encoders, 100 ms angle change",
         f"{'joint':>5} {'signal':>16} {'moves':>5} {'best ms':>8} {'95% CI ms':>16} {'RMSE':>7} {'gain':>6}"]
for j in range(5):
    top, low = chip_of[j]
    a = axis_of(top, j)
    # During a move of joint j only that joint turns, so the chip just above it sees the joint alone.
    g = gyro_angle(top, j, a)
    r = fit(g, j)
    if r: lines.append(f"   J{j+1} {'gyro ' + top:>16} {r[5]:5d} {r[0]:8.1f}   [{r[1]:6.1f},{r[2]:6.1f}] {r[3]:7.3f} {r[4]:6.3f}")
    if j in (1, 2, 3):
        t = tilt_angle(top, a)
        r = fit(t, j)
        if r: lines.append(f"   J{j+1} {'accel tilt ' + top:>16} {r[5]:5d} {r[0]:8.1f}   [{r[1]:6.1f},{r[2]:6.1f}] {r[3]:7.3f} {r[4]:6.3f}")
still = np.all(np.abs(erate) < 0.2, axis=1)
lines.append("")
lines.append("At rest: gyro bias [deg/s] / noise std  " + "  ".join(f"{n} {np.round(G[n][still].mean(0), 2)} / {G[n][still].std(0).mean():.3f}" for n in G))
lines.append("At rest: |accel| [m/s^2] mean / noise std  " + "  ".join(f"{n} {np.linalg.norm(A[n][still], axis=1).mean():.3f} / {A[n][still].std(0).mean():.3f}" for n in A))
txt = "\n".join(lines); print(txt)
open(os.path.join(out, "raw_lag.txt"), "w").write(txt + "\n")
