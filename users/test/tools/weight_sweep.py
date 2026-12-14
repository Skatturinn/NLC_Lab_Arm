#!/usr/bin/env python3
"""weight_sweep.py - Kalman filter on encoder + ESP32-timed IMU joint angles, IMU weight 0 %..100 %.

Filter per joint, state [angle, speed, IMU offset], constant-velocity model (no command guess):
    predict over dt:  angle += speed*dt ; speed unchanged ; uncertainty grows with q_a (acceleration noise)
    encoder reading :  z = angle            + noise, variance r_enc
    IMU reading     :  z = angle + offset   + noise, variance r_imu
Each reading is applied at ITS OWN time: encoders when the Jetson read them, IMU packets at the ESP32 packet
time (ESP32 clock mapped onto the Jetson clock with the smallest delay seen). The filter predicts forward to
each reading, updates, and is sampled on a 10 ms grid for the plots.

IMU weight w: r_enc = S2/(1-w), r_imu = S2/w (S2 = 0.1 deg^2), i.e. per reading the IMU gets fraction w of the
trust. w = 0: encoders only. w = 1: IMU only (no encoder, so no offset state). Between: both, offset learned.

How we pick the best w (no ground truth exists, so look at several things):
  1. predict-the-next-encoder: before each encoder reading is used, how far was the filter's prediction?
     (50 ms ahead; a filter with the right speed predicts well. The filter has not seen that reading.)
  2. predict-the-next-IMU packet (20 ms ahead), same idea for the IMU.
  3. speed error vs an encoder-based reference and vs an IMU-based reference (each favours its own sensor).
  4. 1 s with no encoder readings while moving: worst angle error.
q_a is picked per w from a small grid by metric 1 + 2 (sum of the two normalised).

Usage: weight_sweep.py LOG.csv OUTDIR
"""
import csv, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

S2 = 0.1
Q_BIAS_RATE = 0.1        # deg^2 per s offset drift (= 1e-3 per 10 ms step, as ArmKF)
P_BIAS0 = 0.1
GATE = 5.0
WEIGHTS = [round(0.1 * i, 1) for i in range(11)]
QA_GRID = [3e3, 1e4, 3e4, 1e5, 3e5]
IMU_LAG = float(os.environ.get("IMU_LAG_MS", "0")) / 1000.0


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["phase"] in ("1", "2", "3", "99") and float(r["esp_ms"]) > 0]
    t = np.array([float(r["t"]) for r in rows]); t0 = t[0]; t = t - t0
    e = np.array([[float(r[f"enc{j}"]) for j in range(1, 6)] for r in rows])
    m = np.array([[float(r[f"imu{j}"]) for j in range(1, 6)] for r in rows])
    esp = np.array([float(r["esp_ms"]) for r in rows]) / 1000.0
    # encoder readings: 20 Hz, pick the 5-row phase where values change most
    ch = np.any(np.diff(e, axis=0) != 0, axis=1)
    off = int(np.argmax([ch[o::5].sum() for o in range(5)])) + 1
    enc_idx = np.arange(off, len(t), 5)
    # IMU packets: a new ESP32 time stamp; time = ESP32 clock + smallest arrival offset
    pk = np.where(np.r_[True, np.diff(esp) != 0])[0]
    shift = np.min(t[pk] - esp[pk])
    imu_t = esp[pk] + shift - IMU_LAG   # IMU_LAG: assumed fixed delay of the BNO055 fusion + reading (s)
    return dict(t=t, e=e, m=m, enc_t=t[enc_idx], enc_z=e[enc_idx], imu_t=imu_t, imu_z=m[pk])


def run(D, j, w, qa, enc_gap=None):
    """Event-driven filter for joint j. Returns grid angle/speed + prediction errors."""
    r_enc = S2 / (1 - w) if w < 1 else None
    r_imu = S2 / w if w > 0 else None
    use_bias = r_enc is not None and r_imu is not None
    ev = []   # a sensor with zero trust is still scored (prediction error) but never used
    for tt, z in zip(D["enc_t"], D["enc_z"][:, j]):
        if enc_gap is None or not (enc_gap[0] <= tt < enc_gap[1]):
            ev.append((tt, 0, z))
    ev += [(tt, 1, z) for tt, z in zip(D["imu_t"], D["imu_z"][:, j])]
    ev += [(tt, 2, 0.0) for tt in D["t"]]
    ev.sort(key=lambda x: (x[0], x[1]))
    x = np.array([D["e"][0, j], 0.0, 0.0])
    P = np.diag([0.1, 10.0, P_BIAS0 if use_bias else 0.0])
    tc = ev[0][0]
    G_th, G_om, pe, pi = [], [], [], []
    for tt, kind, z in ev:
        dt = tt - tc
        if dt > 0:
            x = np.array([x[0] + dt * x[1], x[1], x[2]])
            F = np.array([[1, dt, 0], [0, 1, 0], [0, 0, 1]])
            Q = np.zeros((3, 3))
            Q[:2, :2] = qa * np.array([[dt**4 / 4, dt**3 / 2], [dt**3 / 2, dt**2]])
            Q[2, 2] = Q_BIAS_RATE * dt if use_bias else 0.0
            P = F @ P @ F.T + Q
            tc = tt
        if kind == 2:
            G_th.append(x[0]); G_om.append(x[1]); continue
        H = np.array([1.0, 0.0, 1.0 if (kind == 1 and use_bias) else 0.0])
        R = r_enc if kind == 0 else r_imu
        pred = H @ x
        nu = z - pred
        (pe if kind == 0 else pi).append((tt, nu))
        if R is None:
            continue
        S = H @ P @ H + R
        if kind == 1 and use_bias and abs(nu) > max(GATE, 3 * np.sqrt(S)):
            continue
        K = P @ H / S
        x = x + K * nu
        P = P - np.outer(K, H @ P)
    return np.array(G_th), np.array(G_om), np.array(pe), np.array(pi)


def refs(D):
    t = D["t"]
    et, ez = D["enc_t"], D["enc_z"]
    ve = np.zeros_like(ez); ve[1:-1] = (ez[2:] - ez[:-2]) / (et[2:, None] - et[:-2, None])
    it, iz = D["imu_t"], D["imu_z"]
    vi = np.zeros_like(iz); vi[1:-1] = (iz[2:] - iz[:-2]) / (it[2:, None] - it[:-2, None])
    k = np.ones(3) / 3   # light smoothing of the IMU reference (60 ms)
    vi = np.column_stack([np.convolve(vi[:, j], k, "same") for j in range(5)])
    Re = np.column_stack([np.interp(t, et, ve[:, j]) for j in range(5)])
    Ri = np.column_stack([np.interp(t, it, vi[:, j]) for j in range(5)])
    mov = np.zeros(len(t), bool); mov[10:] = np.any(np.abs(D["e"][10:] - D["e"][:-10]) > 0.3, axis=1)
    return Re, Ri, mov


def rms(x): return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def main():
    log, outdir = sys.argv[1], sys.argv[2]; os.makedirs(outdir, exist_ok=True)
    D = load(log); t = D["t"]
    Re, Ri, mov = refs(D)
    mov_t = lambda tt: np.interp(tt, t, mov.astype(float)) > 0.5
    # an encoder gap: 1 s that covers the end of the longest move (speed changes, so guessing it is hard)
    runs, i = [], 0
    while i < len(t):
        if mov[i]:
            s = i
            while i < len(t) and mov[i]: i += 1
            runs.append((s, i))
        i += 1
    s, f = max(runs, key=lambda r: r[1] - r[0]); gap = (t[f] - 0.6, t[f] + 0.4)
    gw = (t >= gap[0]) & (t < gap[1] + 0.5)

    res = {}
    lines = [f"IMU weight sweep, encoder + ESP32-timed IMU (IMU time moved back {IMU_LAG*1000:.0f} ms), constant-velocity Kalman filter (no command guess)",
             f"log {os.path.basename(log)}: {t[-1]:.0f} s, {len(D['enc_t'])} encoder readings, {len(D['imu_t'])} IMU packets",
             "all numbers rms over J1..J5 while moving, unless noted",
             " w(IMU)  q_a    pred-next-enc  pred-next-IMU  speed vs enc-ref  speed vs IMU-ref  still-speed  outage-worst",
             "         deg2/s3   deg (50 ms)    deg (20 ms)     deg/s            deg/s             deg/s        deg"]
    for w in WEIGHTS:
        best = None
        for qa in QA_GRID:
            pe_all, pi_all = [], []
            for j in range(5):
                _, _, pe, pi = run(D, j, w, qa)
                if len(pe): pe_all += [v for tt, v in pe if mov_t(tt)]
                if len(pi): pi_all += [v for tt, v in pi if mov_t(tt)]
            a, b = rms(pe_all), rms(pi_all)
            score = a + b
            # w=0 has no IMU prediction to score, w=1 no encoder: score on what exists
            if best is None or score < best[0]: best = (score, qa, a, b)
        _, qa, a, b = best
        TH, OM, OUT = np.zeros_like(D["e"]), np.zeros_like(D["e"]), []
        pi_all = []
        for j in range(5):
            TH[:, j], OM[:, j], _, _ = run(D, j, w, qa)
            if w < 1:
                th_g, _, _, _ = run(D, j, w, qa, enc_gap=gap)
                OUT.append(np.abs(th_g - D["e"][:, j])[gw].max())
            else:
                OUT.append(np.abs(TH[:, j] - D["e"][:, j])[gw].max())
        se = rms((OM - Re)[mov]); si = rms((OM - Ri)[mov]); st = rms(OM[~mov][50:])
        res[w] = dict(qa=qa, pe=a, pi=b, se=se, si=si, st=st, out=max(OUT), TH=TH, OM=OM)
        lines.append(f"  {int(w * 100):3d}%   {qa:7.0e}   {a:8.3f}       {b:8.3f}        {se:7.2f}           {si:7.2f}         {st:6.2f}       {max(OUT):6.2f}")
        print(lines[-1], flush=True)
    open(os.path.join(outdir, "weight_sweep.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines[:5]))

    # ---- chart 1: speed for each weight, one joint, one busy stretch ----------------------------------
    for j in range(5):
        W = min(len(t), 800); busy = np.convolve(mov.astype(float), np.ones(W), "valid"); s0 = int(np.argmax(busy)); win = slice(s0, s0 + W)
        fig, ax = plt.subplots(4, 3, figsize=(17, 14), sharex=True, sharey=True)
        for k, w in enumerate(WEIGHTS):
            a = ax.flat[k]
            a.plot(t[win], Re[win, j], color="k", lw=2.4, alpha=.25, label="encoder reference")
            a.plot(t[win], Ri[win, j], color="#e7298a", lw=1.0, alpha=.45, label="IMU reference (ESP32 time)")
            a.plot(t[win], res[w]["OM"][win, j], color="#1b9e77", lw=1.1, label="filter speed")
            a.set_title(f"IMU {int(w * 100)}%  /  encoder {100 - int(w * 100)}%   (q_a {res[w]['qa']:.0e})", fontsize=10)
            a.grid(alpha=.3)
            if k % 3 == 0: a.set_ylabel(f"J{j + 1} speed [deg/s]")
        ax.flat[0].legend(fontsize=8)
        ax.flat[11].axis("off")
        lim = 1.25 * np.abs(Re[win, j]).max(); ax.flat[0].set_ylim(-lim, lim)
        for a in ax[-1]: a.set_xlabel("time [s]")
        fig.suptitle(f"[IMU lag {IMU_LAG*1000:.0f} ms]  Filter speed for J{j + 1} as the IMU's share of the trust goes from 0 % (encoders only) to 100 % (IMU only)", fontsize=13)
        fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(outdir, f"11_weight_sweep_speed_J{j + 1}.png"), dpi=95); plt.close(fig)

    # ---- chart 2: how to pick: metrics vs weight ------------------------------------------------------
    x = [int(w * 100) for w in WEIGHTS]
    fig, ax = plt.subplots(2, 2, figsize=(14, 9))
    ax[0, 0].plot(x, [res[w]["pe"] for w in WEIGHTS], "o-", color="#7570b3", label="next encoder reading (50 ms ahead)")
    ax[0, 0].plot(x, [res[w]["pi"] for w in WEIGHTS], "o-", color="#e7298a", label="next IMU packet (20 ms ahead)")
    fig.suptitle(f"How to pick the IMU share (IMU time moved back {IMU_LAG*1000:.0f} ms to cover its measured delay)", fontsize=13)
    ax[0, 0].set_title("1+2. How well the filter predicts the next reading it hasn't seen yet\n(lower = better)"); ax[0, 0].set_ylabel("rms error [deg]")
    ax[0, 1].plot(x, [res[w]["se"] for w in WEIGHTS], "o-", color="#7570b3", label="vs encoder reference")
    ax[0, 1].plot(x, [res[w]["si"] for w in WEIGHTS], "o-", color="#e7298a", label="vs IMU reference")
    ax[0, 1].set_title("3. Speed error while moving (each reference favours its own sensor)"); ax[0, 1].set_ylabel("rms [deg/s]")
    ax[1, 0].plot(x, [res[w]["st"] for w in WEIGHTS], "o-", color="#666")
    ax[1, 0].set_title("Speed while the arm is still (should be 0)"); ax[1, 0].set_ylabel("rms [deg/s]")
    ax[1, 1].plot(x, [res[w]["out"] for w in WEIGHTS], "o-", color="#d95f02")
    ax[1, 1].set_title("4. Worst angle error with no encoder readings for 1 s while moving"); ax[1, 1].set_ylabel("deg"); ax[1, 1].set_yscale("log")
    for a in ax.flat:
        a.set_xlabel("IMU share of the trust [%]   (0 = encoders only, 100 = IMU only)"); a.grid(alpha=.3); a.set_xticks(x)
        if a.get_legend_handles_labels()[0]: a.legend(fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(outdir, "12_weight_sweep_metrics.png"), dpi=100); plt.close(fig)


if __name__ == "__main__":
    main()
