#!/usr/bin/env python3
"""gyro_grid.py LOG [LOG ...] : tune the gyro joint-speed update of the proposal ArmKF (build/replay_bias).
Per log: gyro joint speeds gr1..gr5 (as gyro_filter_test.py: encoder link rotation * kImuMount), then replays
  base:  IMU angles only (current live filter)
  gyro:  IMU angles + gyro speed, for r_gyro x gyro_lag
Scores (encoders = truth, while moving): next-enc = filter angle just before each new encoder reading vs it;
speed = filter speed vs encoder speed; outage = error inside simulated 1 s encoder outages (1 per 5 s, 2 phases).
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


def augment(log, k):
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
    path = os.path.join(SCR, f"gg_aug_{k}.csv"); aug.to_csv(path, index=False)
    A = aug[(aug.phase >= 1) & (aug.esp_ms > 0)].reset_index(drop=True)
    t = A.t_ms.values / 1000
    E = np.column_stack([A[f"enc{j}"].values for j in range(1, 6)])
    newenc = np.r_[True, np.diff(A.enc_t_ms.values) != 0]
    kk = max(1, int(round(0.2 / np.median(np.diff(t)))))
    mov = np.zeros(len(t), bool); mov[kk:] = np.any(np.abs(E[kk:] - E[:-kk]) > 0.3, axis=1)
    ei = np.where(newenc)[0]; te = A.enc_t_ms.values[ei] / 1000
    ve = np.gradient(E[ei], te, axis=0)
    Ve = np.column_stack([np.interp(t, te, ve[:, j]) for j in range(5)])
    return dict(path=path, E=E, newenc=newenc, mov=mov, Ve=Ve)


def run(L, use_gyro, glag, rg, gap=None, ga=300.0):
    o = os.path.join(SCR, "gg_out_%d.csv" % os.getpid())
    g = list(gap) if gap else [0, 0, 0]
    subprocess.run([BIN, L["path"], o, "0.3", "3e5", "31", "0.1", "10", "0.5", "3"] + [str(x) for x in g] +
                   [str(int(use_gyro)), str(glag), str(rg), str(ga)], check=True)
    C = pd.read_csv(o)
    return (np.column_stack([C[f"kf{j}"] for j in range(1, 6)]), np.column_stack([C[f"vel{j}"] for j in range(1, 6)]),
            C.gap.values.astype(bool))


def rms(x): x = np.asarray(x, float); x = x[np.isfinite(x)]; return float(np.sqrt(np.mean(x**2))) if x.size else np.nan


def score(L, ug, glag, rg, ga=300.0):
    th, om, _ = run(L, ug, glag, rg, ga=ga)
    pre = np.r_[np.nan * np.ones((1, 5)), th[:-1]]
    nxt = rms((pre - L["E"])[L["newenc"] & L["mov"]]); sp = rms((om - L["Ve"])[L["mov"]])
    errs = []
    for gp in [(5.0, 1.0, 0.0), (5.0, 1.0, 2.5)]:
        thg, _, gap = run(L, ug, glag, rg, gp, ga); errs.append((thg - L["E"])[gap & L["mov"]])
    errs = np.vstack(errs)
    return nxt, sp, rms(errs), np.max(np.abs(errs)), [rms(errs[:, j]) for j in range(5)]


logs = sys.argv[1:]
Ls = [augment(l, k) for k, l in enumerate(logs)]
rows = []
cfgs = [(n, True, gl, 3.0, ga) for n, gl, ga in (("+ gyro", 15, 1000), ("+ gyro", 15, 2000), ("+ gyro", 15, 5000), ("+ gyro", 10, 2000))] if os.environ.get("GG_EXTRA") else [("IMU angles only", False, 25, 0.3, 300)] + [("+ gyro", True, gl, rg, ga) for gl in (15, 25) for rg in (0.3, 3.0, 10.0) for ga in (100, 300, 1000)]
for name, ug, gl, rg, ga in cfgs:
    s = [score(L, ug, gl, rg, ga) for L in Ls]
    m = np.mean([x[:4] for x in s], axis=0); pj = np.mean([x[4] for x in s], axis=0)
    rows.append((name, gl, rg, *m, pj))
    print(f"{name:16s} lag {gl:3d} ms r_gyro {rg:4.1f} acc {ga:5d} | next-enc {m[0]:.3f} deg  speed {m[1]:.2f} deg/s  outage {m[2]:.3f} deg  worst {m[3]:.2f} | outage J1..J5 " +
          " ".join(f"{v:.2f}" for v in pj), flush=True)
