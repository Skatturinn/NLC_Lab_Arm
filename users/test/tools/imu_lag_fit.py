#!/usr/bin/env python3
"""imu_lag_fit.py LOG.csv OUTDIR - least-squares estimate of the IMU delay from a joint_sweep_test log.

Comparing angles directly does not work: while a joint moves at constant speed, a time shift L looks exactly
like a constant angle offset v*L, and the IMU has an offset of its own. So the angle CHANGE over a window W is
compared, which cancels any offset:
    d_imu(t_i)   = imu(t_i) - imu(t_i - W)                    (IMU at its ESP32 packet times)
    d_enc(t_i,L) = enc(t_i - L) - enc(t_i - L - W)            (encoder linearly interpolated between its
                                                               20 Hz reads, stamped when GetAngles returned)
    RMSE(L)      = sqrt(mean_i (d_imu - d_enc)^2),  W = 100 ms
Samples: each move from 300 ms before it starts to 300 ms after it stops (the starts and stops carry the
timing information). "gain fitted": d_imu = k*d_enc, k by least squares (J2 reads ~8 % more than the encoder).
L is scanned from -50 to 150 ms in 1 ms steps; the minimum is refined with a parabola through the 3 lowest
points. The 95 % interval comes from a bootstrap over the moves (each joint has an up and a down move).
"""
import os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

log, outdir = sys.argv[1], sys.argv[2]
os.makedirs(outdir, exist_ok=True)
D = np.genfromtxt(log, delimiter=",", names=True)
T, joint, esp = D["t_ms"], D["joint"].astype(int), D["esp_ms"]
LAGS = np.arange(-50, 151, 1.0)
rng = np.random.default_rng(0)

W = 100.0

SPEED = D["speed"].astype(int) if "speed" in D.dtype.names else np.zeros(len(T), int)
OUTNAME = sys.argv[3] if len(sys.argv) > 3 else "22_imu_delay_rmse"

def moves_of(j, sp):
    """(sum of squares per lag, n, gain-fitted sum of squares per lag, d_enc at lag, d_imu) for each move."""
    m = (joint == j) & (SPEED == sp)
    idx = np.where(m)[0]
    if len(idx) == 0: return []
    a, b = idx[0], idx[-1] + 1
    et, ev = D["enc_t_ms"][a:b], D[f"enc{j}"][a:b]
    k = np.r_[True, np.diff(et) != 0]; et, ev = et[k], ev[k]
    it, iv = D["imu_t_ms"][a:b], D[f"imu{j}"][a:b]
    k = np.r_[True, np.diff(esp[a:b]) != 0]; it, iv = it[k], iv[k]
    speed = np.gradient(ev, et) * 1000.0
    mt = et[np.abs(speed) > 5.0]
    out = []
    if len(mt) == 0: return out
    cuts = np.r_[0, np.where(np.diff(mt) > 300)[0] + 1, len(mt)]
    for s_, e_ in zip(cuts[:-1], cuts[1:]):
        t0, t1 = mt[s_] - 300, mt[e_ - 1] + 300
        sel = (it >= max(t0, it[0] + W)) & (it <= t1) & (it - 150 - W > et[0]) & (it + 50 < et[-1])
        if sel.sum() <= 10: continue
        ti = it[sel]
        d_imu = iv[sel] - np.interp(ti - W, it, iv)
        DE = np.array([np.interp(ti - L, et, ev) - np.interp(ti - L - W, et, ev) for L in LAGS])  # [lag, sample]
        ss = ((d_imu - DE) ** 2).sum(1)
        out.append((ss, len(ti), DE, d_imu))
    return out

def curve(moves):
    return np.sqrt(sum(m[0] for m in moves) / sum(m[1] for m in moves))

def curve_gain(moves):
    DE = np.concatenate([m[2] for m in moves], 1); DI = np.concatenate([m[3] for m in moves])
    k = (DE @ DI) / np.maximum((DE ** 2).sum(1), 1e-9)
    return np.sqrt(((DI - k[:, None] * DE) ** 2).mean(1)), k

def best(c):
    i = int(np.argmin(c)); i = min(max(i, 1), len(LAGS) - 2)
    y0, y1, y2 = c[i - 1:i + 2]
    d = (y0 - y2) / (2 * (y0 - 2 * y1 + y2)) if (y0 - 2 * y1 + y2) > 0 else 0.0
    return LAGS[i] + d, c[i]

def ci(moves, n=1000):
    b = [best(curve([moves[k] for k in rng.integers(0, len(moves), len(moves))]))[0] for _ in range(n)]
    return np.percentile(b, [2.5, 97.5])

speeds = sorted(set(SPEED[joint > 0])); speeds = [s for s in speeds if s > 0] or [0]
txt = ["IMU delay by least squares (RMSE of the 100 ms angle change, IMU vs encoder delayed by L).",
       "Encoder stamped when GetAngles returned. 95% CI: bootstrap over moves (1000 resamples).",
       "joint speed moves samples  best [ms]   95% CI [ms]     RMSE best  at 0 ms  at 30 ms | gain fitted: best   k"]
C = {speeds[0]: "#d95f02", speeds[-1]: "#1b9e77"} if len(speeds) > 1 else {speeds[0]: "#d95f02"}
fig, axs = plt.subplots(2, 3, figsize=(15, 8)); axs = axs.ravel()
pool = {sp: [] for sp in speeds}
summary = {}
def row(label, sp, mv):
    c = curve(mv); L, r = best(c); lo, hi = ci(mv)
    cg, kk = curve_gain(mv); Lg, _ = best(cg)
    k_at = kk[int(np.argmin(np.abs(LAGS - Lg)))]
    ns = sum(m[1] for m in mv)
    txt.append(f"  {label:4s} {sp:4d}  {len(mv):4d}  {ns:6d}   {L:6.1f}   [{lo:5.1f}, {hi:5.1f}]     {r:6.3f}   {c[LAGS==0][0]:6.3f}   {c[LAGS==30][0]:6.3f}  |   {Lg:6.1f}  {k_at:5.3f}")
    return c, L, lo, hi
for j in range(1, 6):
    ax = axs[j - 1]
    for sp in speeds:
        mv = moves_of(j, sp)
        if not mv: continue
        pool[sp] += mv
        c, L, lo, hi = row(f"J{j}", sp, mv)
        summary[(j, sp)] = (L, lo, hi)
        ax.plot(LAGS, c, color=C[sp], label=f"speed {sp}: best {L:.0f} ms [{lo:.0f}-{hi:.0f}]")
        ax.axvspan(lo, hi, color=C[sp], alpha=0.15)
    ax.axvline(30, color="k", ls=":", lw=0.8, label="30 ms (current)")
    ax.set_title(f"J{j}", fontsize=10); ax.legend(fontsize=7)
    ax.set_xlabel("IMU delay L [ms]"); ax.set_ylabel("RMSE of 100 ms change [deg]"); ax.grid(alpha=0.3)
ax = axs[5]
for sp in speeds:
    c, L, lo, hi = row("all", sp, pool[sp])
    ax.plot(LAGS, c, color=C[sp], label=f"speed {sp}: best {L:.0f} ms [{lo:.0f}-{hi:.0f}]")
    ax.axvspan(lo, hi, color=C[sp], alpha=0.15)
if len(speeds) > 1:
    allm = sum(pool.values(), [])
    c, L, lo, hi = row("all", 0, allm)
    txt[-1] = txt[-1].replace("all     0", "all  both")
    ax.plot(LAGS, c, color="k", lw=1.5, label=f"both: best {L:.0f} ms [{lo:.0f}-{hi:.0f}]")
ax.axvline(30, color="k", ls=":", lw=0.8)
ax.set_title("J1..J5 pooled", fontsize=10); ax.legend(fontsize=7)
ax.set_xlabel("IMU delay L [ms]"); ax.set_ylabel("RMSE [deg]"); ax.grid(alpha=0.3)
fig.suptitle("IMU delay vs encoder: RMSE of [IMU change over 100 ms] - [encoder change, delayed by L]. Shaded: 95% CI")
fig.tight_layout(rect=(0, 0, 1, 0.95)); fig.savefig(os.path.join(outdir, OUTNAME + ".png"), dpi=95); plt.close(fig)
open(os.path.join(outdir, OUTNAME + ".txt"), "w").write("\n".join(txt) + "\n")
print("\n".join(txt))
