#!/usr/bin/env python3
"""gyro_filter_test.py LOG OUTDIR : does adding the gyro to the filter give a better estimate? (gyro_sweep log)

1. Gyro joint speeds per packet (same as gyro_lag_fit.py: encoder link rotation * measured mounting), written as
   gr1..gr5 into a copy of the log. (Uses the logged encoder angles to turn the gyro into joint axes; inside the
   live filter that would be the filter's own angles. During simulated outages this is a small advantage.)
2. Replays the proposal ArmKF (build/replay_bias) with: encoders only / + IMU angles / + IMU angles + gyro /
   + gyro only, and scores (encoders = truth):
     next-enc   filter angle just before each new encoder reading vs that reading, while moving [deg]
     speed      filter speed vs encoder speed (central difference) while moving [deg/s]
     outage     filter angle - encoder inside simulated 1 s encoder outages (1 every 5 s), while moving [deg]
     worst      max |filter - encoder| in those outages [deg]
     still-spd  rms filter speed while still [deg/s]
"""
import sys, os, subprocess
import numpy as np
import pandas as pd
sys.path.insert(0, os.path.dirname(__file__))
from mount_fit import mul, rot, axang, Z, mY, links
from mount_compare import MEASURED, nq

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "..", "build", "replay_bias")
SCR = os.environ.get("SCRATCH", "/tmp")
log, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)

d = pd.read_csv(log)
pk = d[(d.phase >= 1) & (d.esp_ms > 0)].drop_duplicates("esp_ms").reset_index(drop=True)
Lk = links(np.column_stack([pk[f"enc{j}"].values for j in range(1, 7)]))
w = {n: rot(mul(Lk[n], np.repeat(nq(MEASURED[n]), len(pk), 0)), np.column_stack([pk[f"gyro_{n}_{c}"].values for c in "xyz"]))
     for n in ["base", "arm", "fore", "wrist"]}
e = np.column_stack([pk[f"enc{j}"].values for j in range(1, 6)])
a2 = rot(axang(Z, e[:, 0]), np.tile(mY, (len(pk), 1)))
fore = mul(mul(axang(Z, e[:, 0]), axang(mY, e[:, 1])), axang(mY, e[:, 2]))
a5 = rot(mul(fore, axang(mY, e[:, 3])), np.tile(Z, (len(pk), 1)))
dot = lambda a, b: np.sum(a * b, axis=1)
rate = np.column_stack([dot(w["arm"] - w["base"], np.tile(Z, (len(pk), 1))), dot(w["arm"] - w["base"], a2),
                        dot(w["fore"] - w["arm"], a2), dot(w["wrist"] - w["fore"], a2), dot(w["wrist"] - w["fore"], a5)])
gr = pd.DataFrame(rate, columns=[f"gr{j}" for j in range(1, 6)]); gr["esp_ms"] = pk.esp_ms.values
aug = d.merge(gr, on="esp_ms", how="left").fillna({f"gr{j}": 0.0 for j in range(1, 6)})
aug_path = os.path.join(SCR, "gyro_aug.csv"); aug.to_csv(aug_path, index=False)

# truth / masks on the replay rows (phase >= 1 and a packet)
A = aug[(aug.phase >= 1) & (aug.esp_ms > 0)].reset_index(drop=True)
t = A.t_ms.values / 1000
E = np.column_stack([A[f"enc{j}"].values for j in range(1, 6)])
newenc = np.r_[True, np.diff(A.enc_t_ms.values) != 0]
k = max(1, int(round(0.2 / np.median(np.diff(t)))))
mov = np.zeros(len(t), bool); mov[k:] = np.any(np.abs(E[k:] - E[:-k]) > 0.3, axis=1)
wn = int(round(1.0 / np.median(np.diff(t))))
still = ~(np.convolve(mov.astype(float), np.ones(2 * wn + 1), "same") > 0)
ei = np.where(newenc)[0]; te = A.enc_t_ms.values[ei] / 1000
ve = np.gradient(E[ei], te, axis=0)
Ve = np.column_stack([np.interp(t, te, ve[:, j]) for j in range(5)])


def run(share, use_gyro, gap=None, qlag=31, glag=26, rg=0.3):
    o = os.path.join(SCR, "gft_%d.csv" % os.getpid())
    g = list(gap) if gap else [0, 0, 0]
    subprocess.run([BIN, aug_path, o, str(share), "3e5", str(qlag), "0.1", "10", "0.5", "3"] + [str(x) for x in g] +
                   [str(int(use_gyro)), str(glag), str(rg)], check=True)
    C = pd.read_csv(o)
    return np.column_stack([C[f"kf{j}"] for j in range(1, 6)]), np.column_stack([C[f"vel{j}"] for j in range(1, 6)]), C.gap.values.astype(bool)


def rms(x): x = np.asarray(x, float); x = x[np.isfinite(x)]; return float(np.sqrt(np.mean(x**2))) if x.size else np.nan


CFG = [("encoders only", 0.0, False), ("+ IMU angles (now)", 0.3, False), ("+ IMU angles + gyro", 0.3, True), ("+ gyro only", 0.0, True)]
lines = [f"{os.path.basename(log)}: proposal ArmKF replays (IMU angle lag 31 ms, gyro lag 26 ms, r_gyro 0.3)",
         f"{'filter':24s} {'next-enc':>9} {'speed':>7} {'outage':>7} {'worst':>6} {'still-spd':>9}   outage per joint J1..J5",
         f"{'':24s} {'deg':>9} {'deg/s':>7} {'deg':>7} {'deg':>6} {'deg/s':>9}"]
for name, share, ug in CFG:
    th, om, _ = run(share, ug)
    pre = np.r_[np.nan * np.ones((1, 5)), th[:-1]]           # angle just before this row's update
    m = newenc & mov
    nxt = rms((pre - E)[m]); sp = rms((om - Ve)[mov]); ss = rms(om[still])
    errs, ej = [], []
    for gp in [(5.0, 1.0, 0.0), (5.0, 1.0, 2.5)]:
        thg, _, gap = run(share, ug, gp)
        errs.append((thg - E)[gap & mov]); ej.append((thg - E)[gap])
    errs = np.vstack(errs); ej = np.vstack(ej)
    lines.append(f"{name:24s} {nxt:9.3f} {sp:7.2f} {rms(errs):7.3f} {np.max(np.abs(ej)):6.2f} {ss:9.3f}   " +
                 " ".join(f"{rms(errs[:, j]):5.2f}" for j in range(5)))
txt = "\n".join(lines); print(txt)
open(os.path.join(out, "gyro_filter_test.txt"), "w").write(txt + "\n")
