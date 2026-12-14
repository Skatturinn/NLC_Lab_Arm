#!/usr/bin/env python3
"""bias_tune.py OUTDIR : tune the motion-dependent IMU-offset noise of the proposal ArmKF (build/replay_bias).

For each setting, replays the logs and scores (encoders = truth):
  still_err  rms of (IMU - offset - encoder) while the arm is still = the angle the filter would hold if the
             encoders dropped out right then (the offset's job)                              [deg]
  move_err   rms of the prediction error of each IMU packet while moving                       [deg]
  still_vel  rms filter speed while still (offset wander leaking into the speed)               [deg/s]
  wander     floor log only: how far the offsets moved during the 300 s still phase (max |db|) [deg]
"""
import os, sys, subprocess, itertools
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "..", "build", "replay_bias")
LOGS = {
    "floor":  "logs/drift_floor.csv",        # 300 s still on floor, arm-made shakes
    "table":  "logs/drift_shake.csv",        # table tapping + 5 pose rounds
    "sweep":  "logs/joint_sweep_long.csv",   # 100 moves of 30 deg
    "home":   "logs/home_test.csv",          # moves + home
}
SCR = os.environ.get("SCRATCH", "/tmp")


def load_log(path):
    d = pd.read_csv(path)
    t = d["t"].values if "t" in d else d["t_ms"].values / 1000.0
    keep = (d.phase.values >= 1) & (d.esp_ms.values > 0)
    d = d[keep].reset_index(drop=True); t = t[keep]
    enc = np.column_stack([d[f"enc{j}"].values for j in range(1, 6)])
    imu = np.column_stack([d[f"imu{j}"].values for j in range(1, 6)])
    # moving: any joint's encoder changed > 0.3 deg over 0.2 s; still: no motion within +-1 s
    k = max(1, int(round(0.2 / np.median(np.diff(t)))))
    mv = np.zeros(len(t), bool); mv[k:] = np.any(np.abs(enc[k:] - enc[:-k]) > 0.3, axis=1)
    w = int(round(1.0 / np.median(np.diff(t))))
    near = np.convolve(mv.astype(float), np.ones(2 * w + 1), "same") > 0
    return dict(t=t, ph=d.phase.values, enc=enc, imu=imu, mov=mv, still=~near)


def rms(x):
    x = np.asarray(x, float); x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float("nan")


def run(log, qs, qm, vs, vm, share=0.3, qa=3e5, lag=31, gap=None):
    out = os.path.join(SCR, "rb_%d.csv" % os.getpid())
    extra = [str(x) for x in gap] if gap else []
    subprocess.run([BIN, log, out, str(share), str(qa), str(lag), str(qs), str(qm), str(vs), str(vm)] + extra, check=True)
    C = pd.read_csv(out)
    g = lambda p: np.column_stack([C[f"{p}{j}"].values for j in range(1, 6)])
    return dict(b=g("b"), v=g("vel"), ii=g("ii"), th=g("kf"), gap=C["gap"].values.astype(bool))


GAPS = [(5.0, 1.0, 0.0), (5.0, 1.0, 2.5)]   # 1 s encoder outage every 5 s, two phases


def score(L, R, floor=False, log=None, args=None):
    """Outage errors: filter angle - encoder inside simulated 1 s encoder outages (honest: the encoder
    readings scored are ones the filter never saw)."""
    st, mv = L["still"], L["mov"]
    es, em, ej = [], [], []
    for gp in GAPS:
        G = run(log, *args, gap=gp)
        e = G["th"] - L["enc"]
        es.append(e[G["gap"] & st]); em.append(e[G["gap"] & mv]); ej.append(e[G["gap"]])
    es, em, ej = np.vstack(es), np.vstack(em), np.vstack(ej)
    s = dict(still_err=rms(es), move_err=rms(em), worst=float(np.nanmax(np.abs(ej))) if ej.size else np.nan,
             still_vel=rms(R["v"][st]), still_err_j=[rms(es[:, j]) for j in range(5)], move_err_j=[rms(em[:, j]) for j in range(5)])
    if floor:
        q = np.where(L["ph"] == 1)[0]
        s["wander"] = float(np.max(np.abs(R["b"][q] - R["b"][q[0]])))
    return s


def main():
    outdir = sys.argv[1]; os.makedirs(outdir, exist_ok=True)
    Ls = {k: load_log(v) for k, v in LOGS.items() if os.path.exists(v)}
    grid = []
    for qs, qm in itertools.product([0.1, 1e-2, 1e-3, 1e-4, 0.0], [0.1, 0.3, 1.0, 3.0, 10.0, 30.0]):
        grid.append((qs, qm, 1.0, 5.0))
    for vs, vm in [(0.5, 3.0), (2.0, 10.0), (1.0, 2.0), (3.0, 15.0)]:
        grid.append(("best", "best", vs, vm))
    rows = []

    def eval_one(qs, qm, vs, vm):
        r = dict(q_still=qs, q_move=qm, v_still=vs, v_move=vm)
        for k, L in Ls.items():
            s = score(L, run(LOGS[k], qs, qm, vs, vm), floor=(k == "floor"), log=LOGS[k], args=(qs, qm, vs, vm))
            for m, v in s.items(): r[f"{k}_{m}"] = v
        # overall: mean still_err over logs (the angle error in an encoder outage), move_err as tie-break
        r["still_err"] = np.mean([r[f"{k}_still_err"] for k in Ls])
        r["move_err"] = np.mean([r[f"{k}_move_err"] for k in Ls])
        r["still_vel"] = np.mean([r[f"{k}_still_vel"] for k in Ls])
        r["worst"] = max(r[f"{k}_worst"] for k in Ls)
        print(f"q_still {qs:<7g} q_move {qm:<5g} v {vs:g}-{vm:g}:  still_err {r['still_err']:.4f}  move_err {r['move_err']:.4f}  "
              f"still_vel {r['still_vel']:.3f}  worst {r['worst']:.2f}  floor wander {r.get('floor_wander', float('nan')):.3f}", flush=True)
        return r

    for g in grid[:30]: rows.append(eval_one(*g))
    df = pd.DataFrame(rows)
    df["score"] = df.still_err + df.move_err
    best = df.sort_values("score").iloc[0]
    for _, _, vs, vm in grid[30:]: rows.append(eval_one(best.q_still, best.q_move, vs, vm))
    df = pd.DataFrame(rows)
    df.drop(columns=[c for c in df.columns if c.endswith("_j")]).to_csv(os.path.join(outdir, "bias_tune.csv"), index=False)
    df.to_pickle(os.path.join(outdir, "bias_tune.pkl"))


if __name__ == "__main__":
    main()
