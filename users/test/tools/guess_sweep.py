#!/usr/bin/env python3
"""guess_sweep.py - how much should the filter trust the speed GUESS from the move command?

Same event-timed Kalman filter as weight_sweep.py (encoder + ESP32-timed IMU, IMU moved back IMU_LAG_MS,
IMU share fixed at IMU_SHARE), plus the command guess u blended into the speed every 10 ms:

    speed <- (1 - g) * speed + g * u          g = guess share, 0 % .. 100 %
    (the uncertainty follows the same blend, plus g^2 * SIG_U^2 for the guess's own error)

g = 0   : pure measurement (constant-speed model, no guess)
g = 0.8 : what the current code does (0.2 * speed + 0.8 * u)
g = 1   : speed is the guess, measurements only move the angle

Two guesses:
  code   : u exactly as the robot computed it live (logged guess_v), v_max = speed% * 160 deg/s
  fitted : same formula, v_max fitted to this log (least squares of the reference speed)
         u_i = (target_i - angle_i) * v_max / max_k |target_k - angle_k|   while a move is active and max err > 1 deg

Usage: guess_sweep.py LOG.csv OUTDIR      (LOG from live_kf_test with cmd_* / guess_v* columns)
"""
import csv, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

S2 = 0.1
IMU_SHARE = float(os.environ.get("IMU_SHARE", "0.5"))
IMU_LAG = float(os.environ.get("IMU_LAG_MS", "30")) / 1000.0
SIG_U2 = 25.0             # (5 deg/s)^2: how wrong one guess is assumed to be
Q_BIAS_RATE, P_BIAS0, GATE = 0.1, 0.1, 5.0
SHARES = [round(0.1 * i, 1) for i in range(11)]
QA_GRID = [1e4, 3e4, 1e5, 3e5, 1e6]


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["phase"] in ("1", "2", "3", "99") and float(r["esp_ms"]) > 0]
    t = np.array([float(r["t"]) for r in rows]); t = t - t[0]
    e = np.array([[float(r[f"enc{j}"]) for j in range(1, 6)] for r in rows])
    m = np.array([[float(r[f"imu{j}"]) for j in range(1, 6)] for r in rows])
    esp = np.array([float(r["esp_ms"]) for r in rows]) / 1000.0
    act = np.array([int(r["cmd_active"]) for r in rows]).astype(bool)
    spd = np.array([float(r["cmd_speed"]) for r in rows])
    tgt = np.array([[float(r[f"cmd_tgt{j}"]) for j in range(1, 6)] for r in rows])
    gv = np.array([[float(r[f"guess_v{j}"]) for j in range(1, 6)] for r in rows])
    ch = np.any(np.diff(e, axis=0) != 0, axis=1)
    off = int(np.argmax([ch[o::5].sum() for o in range(5)])) + 1
    enc_idx = np.arange(off, len(t), 5)
    pk = np.where(np.r_[True, np.diff(esp) != 0])[0]
    imu_t = esp[pk] + np.min(t[pk] - esp[pk]) - IMU_LAG
    return dict(t=t, e=e, m=m, act=act, spd=spd, tgt=tgt, gv=gv,
                enc_t=t[enc_idx], enc_z=e[enc_idx], imu_t=imu_t, imu_z=m[pk])


def refs(D):
    t = D["t"]; et, ez = D["enc_t"], D["enc_z"]
    ve = np.zeros_like(ez); ve[1:-1] = (ez[2:] - ez[:-2]) / (et[2:, None] - et[:-2, None])
    it, iz = D["imu_t"], D["imu_z"]
    vi = np.zeros_like(iz); vi[1:-1] = (iz[2:] - iz[:-2]) / (it[2:, None] - it[:-2, None])
    vi = np.column_stack([np.convolve(vi[:, j], np.ones(3) / 3, "same") for j in range(5)])
    Re = np.column_stack([np.interp(t, et, ve[:, j]) for j in range(5)])
    Ri = np.column_stack([np.interp(t, it, vi[:, j]) for j in range(5)])
    mov = np.zeros(len(t), bool); mov[10:] = np.any(np.abs(D["e"][10:] - D["e"][:-10]) > 0.3, axis=1)
    return Re, Ri, mov


def guess_shape(D):
    """u for v_max = 1 deg/s, from the logged command and the encoder angle (J1..J5 only; J6 not moved)."""
    err = D["tgt"] - D["e"]
    mx = np.abs(err).max(axis=1)
    on = D["act"] & (mx > 1.0)
    U = np.zeros_like(err)
    U[on] = err[on] / mx[on, None]
    return U


def guess_per_joint(D, v, tau=0.15):
    """Each joint on its own: full speed v toward its target, slowing over the last v*tau degrees."""
    err = D["tgt"] - D["e"]
    mx = np.abs(err).max(axis=1)
    on = D["act"] & (mx > 1.0)
    U = np.clip(err / tau, -v, v)
    U[~on] = 0.0
    return U


def run(D, j, w, qa, g, U, enc_gap=None):
    r_enc = S2 / (1 - w) if w < 1 else None
    r_imu = S2 / w if w > 0 else None
    use_bias = r_enc is not None and r_imu is not None
    ev = [(tt, 0, z) for tt, z in zip(D["enc_t"], D["enc_z"][:, j]) if enc_gap is None or not (enc_gap[0] <= tt < enc_gap[1])]
    ev += [(tt, 1, z) for tt, z in zip(D["imu_t"], D["imu_z"][:, j])]
    ev += [(tt, 2, k) for k, tt in enumerate(D["t"])]
    ev.sort(key=lambda x: (x[0], x[1]))
    x = np.array([D["e"][0, j], 0.0, 0.0]); P = np.diag([0.1, 10.0, P_BIAS0 if use_bias else 0.0])
    tc = ev[0][0]; G_th, G_om, pe, pi = [], [], [], []
    for tt, kind, z in ev:
        dt = tt - tc
        if dt > 0:
            x = np.array([x[0] + dt * x[1], x[1], x[2]])
            F = np.array([[1, dt, 0], [0, 1, 0], [0, 0, 1]])
            Q = np.zeros((3, 3)); Q[:2, :2] = qa * np.array([[dt**4 / 4, dt**3 / 2], [dt**3 / 2, dt**2]])
            Q[2, 2] = Q_BIAS_RATE * dt if use_bias else 0.0
            P = F @ P @ F.T + Q; tc = tt
        if kind == 2:
            if g > 0:   # the guess blend, once per 10 ms like the robot's filter thread
                u = U[int(z), j]
                x[1] = (1 - g) * x[1] + g * u
                B = np.diag([1.0, 1 - g, 1.0]); P = B @ P @ B.T; P[1, 1] += g * g * SIG_U2
            G_th.append(x[0]); G_om.append(x[1]); continue
        H = np.array([1.0, 0.0, 1.0 if (kind == 1 and use_bias) else 0.0])
        R = r_enc if kind == 0 else r_imu
        nu = z - H @ x
        (pe if kind == 0 else pi).append((tt, nu))
        if R is None: continue
        S = H @ P @ H + R
        if kind == 1 and use_bias and abs(nu) > max(GATE, 3 * np.sqrt(S)): continue
        K = P @ H / S; x = x + K * nu; P = P - np.outer(K, H @ P)
    return np.array(G_th), np.array(G_om), pe, pi


def rms(x): return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def main():
    log, outdir = sys.argv[1], sys.argv[2]; os.makedirs(outdir, exist_ok=True)
    D = load(log); t = D["t"]; Re, Ri, mov = refs(D)
    mv = lambda tt: np.interp(tt, t, mov.astype(float)) > 0.5
    shape = guess_shape(D)
    on = np.any(shape != 0, axis=1)
    # fit v_max: least squares of Re = v * shape over the rows where the guess is on
    a = shape[on].ravel(); b = Re[on].ravel(); v_fit = float(a @ b / (a @ a))
    speeds = np.unique(D["spd"][D["act"]])
    v_code = float(speeds.max()) / 100 * 160 if len(speeds) else 16.0
    lines = [f"Guess sweep on {os.path.basename(log)} ({t[-1]:.0f} s). IMU share {IMU_SHARE*100:.0f} %, IMU moved back {IMU_LAG*1000:.0f} ms.",
             f"command speed(s) used: {speeds}; code's v_max = {v_code:.1f} deg/s; fitted v_max = {v_fit:.1f} deg/s",
             f"logged guess vs my recomputed code guess (check): rms diff {rms((D['gv'] - v_code * shape)[on]):.2f} deg/s",
             f"guess alone vs encoder reference while moving: code {rms((D['gv'] - Re)[mov]):.2f} deg/s, fitted {rms((v_fit * shape - Re)[mov]):.2f} deg/s"]
    # where the guess is on but the arm is not moving yet / any more
    lines.append(f"rows with guess on: {on.mean()*100:.0f} %, arm moving: {mov.mean()*100:.0f} %, guess on while still: {(on & ~mov).mean()*100:.0f} %")
    print("\n".join(lines), flush=True)
    runs, i = [], 0
    while i < len(t):
        if mov[i]:
            s = i
            while i < len(t) and mov[i]: i += 1
            runs.append((s, i))
        i += 1
    s, f = max(runs, key=lambda r: r[1] - r[0]); gap = (t[f] - 0.6, t[f] + 0.4)
    gw = (t >= gap[0]) & (t < gap[1] + 0.5)
    hdr = " guess    q_a      pred-next-enc  pred-next-IMU  speed vs enc-ref  speed vs IMU-ref  still-speed  outage-worst"
    res = {}
    # per-joint guess: fit v on the rows where a joint is far from its target
    far = D["act"][:, None] & (np.abs(D["tgt"] - D["e"]) > 3.0)
    v_pj = float(np.median(np.abs(Re[far]))) if far.any() else v_fit
    lines.append(f"per-joint guess: v = {v_pj:.1f} deg/s; alone vs encoder reference while moving: {rms((guess_per_joint(D, v_pj) - Re)[mov]):.2f} deg/s")
    print(lines[-1], flush=True)
    GUESSES = (("code", D["gv"]), ("fitted", v_fit * shape), ("per-joint", guess_per_joint(D, v_pj)))
    for name, U in GUESSES:
        lines += ["", f"=== guess = {name} ===", hdr]
        for g in SHARES:
            best = None
            for qa in QA_GRID:
                PE, PI = [], []
                for j in range(5):
                    _, _, pe, pi = run(D, j, IMU_SHARE, qa, g, U)
                    PE += [v for tt, v in pe if mv(tt)]; PI += [v for tt, v in pi if mv(tt)]
                sc = rms(PE) + rms(PI)
                if best is None or sc < best[0]: best = (sc, qa, rms(PE), rms(PI))
            _, qa, a1, b1 = best
            TH = np.zeros_like(D["e"]); OM = np.zeros_like(D["e"]); OUT = []
            for j in range(5):
                TH[:, j], OM[:, j], _, _ = run(D, j, IMU_SHARE, qa, g, U)
                th_g, _, _, _ = run(D, j, IMU_SHARE, qa, g, U, enc_gap=gap)
                OUT.append(np.abs(th_g - D["e"][:, j])[gw].max())
            r = dict(qa=qa, pe=a1, pi=b1, se=rms((OM - Re)[mov]), si=rms((OM - Ri)[mov]), st=rms(OM[~mov][50:]), out=max(OUT), OM=OM)
            res[(name, g)] = r
            lines.append(f"  {int(g*100):3d}%   {qa:7.0e}    {a1:8.3f}       {b1:8.3f}        {r['se']:7.2f}           {r['si']:7.2f}         {r['st']:6.2f}       {r['out']:6.2f}")
            print(lines[-1], flush=True)
    open(os.path.join(outdir, "guess_sweep.txt"), "w").write("\n".join(lines) + "\n")

    # chart: metrics vs guess share, both guesses
    x = [int(g * 100) for g in SHARES]
    fig, ax = plt.subplots(2, 2, figsize=(14, 9))
    for name, ls in (("code", "--"), ("fitted", "-"), ("per-joint", ":")):
        lab = {"code": f"code guess (all joints together, {v_code:.0f} deg/s)", "fitted": f"same, fitted {v_fit:.0f} deg/s",
               "per-joint": f"per-joint guess ({v_pj:.0f} deg/s each)"}[name]
        ax[0, 0].plot(x, [res[(name, g)]["pe"] + res[(name, g)]["pi"] for g in SHARES], "o" + ls, label=lab)
        ax[0, 1].plot(x, [res[(name, g)]["se"] for g in SHARES], "o" + ls, label=lab)
        ax[1, 0].plot(x, [res[(name, g)]["st"] for g in SHARES], "o" + ls, label=lab)
        ax[1, 1].plot(x, [res[(name, g)]["out"] for g in SHARES], "o" + ls, label=lab)
    ax[0, 0].set_title("Predicting the next encoder + next IMU reading (sum, lower = better)"); ax[0, 0].set_ylabel("deg")
    ax[0, 1].set_title("Speed error while moving vs encoder reference"); ax[0, 1].set_ylabel("deg/s")
    ax[1, 0].set_title("Speed while still (should be 0)"); ax[1, 0].set_ylabel("deg/s")
    ax[1, 1].set_title("Worst angle error, 1 s with no encoder readings (end of a move)"); ax[1, 1].set_ylabel("deg")
    for a in ax.flat:
        a.axvline(80, color="#d95f02", lw=1, alpha=.5); a.set_xticks(x); a.grid(alpha=.3); a.legend(fontsize=9)
        a.set_xlabel("guess share [%]   (0 = pure measurement; 80 = current code; 100 = speed is the guess)")
    fig.suptitle(f"How much to trust the command guess (IMU share {IMU_SHARE*100:.0f} %, ESP32-timed)", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(outdir, "13_guess_sweep_metrics.png"), dpi=100); plt.close(fig)

    # chart: J1..J3 speed at 0 %, 20 %, 50 %, 80 % guess (fitted and code)
    W = min(len(t), 900); busy = np.convolve(mov.astype(float), np.ones(W), "valid"); s0 = int(np.argmax(busy)); win = slice(s0, s0 + W)
    picks = [0.0, 0.2, 0.5, 0.8]
    fig, ax = plt.subplots(3, len(picks), figsize=(18, 10), sharex=True)
    for r_, j in enumerate((0, 1, 2)):
        lim = 1.3 * max(5, np.abs(Re[win, j]).max())
        for c, g in enumerate(picks):
            a = ax[r_, c]
            a.plot(t[win], Re[win, j], color="k", lw=2.4, alpha=.25, label="encoder reference")
            a.plot(t[win], D["gv"][win, j], color="#d95f02", lw=0.9, alpha=.6, label="code guess u")
            a.plot(t[win], GUESSES[2][1][win, j], color="#1b9e77", lw=0.9, alpha=.5, label="per-joint guess")
            a.plot(t[win], res[("code", g)]["OM"][win, j], color="#d95f02", lw=1.3, ls="--", label="filter, code guess")
            a.plot(t[win], res[("fitted", g)]["OM"][win, j], color="#7570b3", lw=1.1, label="filter, fitted guess")
            a.plot(t[win], res[("per-joint", g)]["OM"][win, j], color="#1b9e77", lw=1.3, label="filter, per-joint guess")
            a.set_ylim(-lim, lim); a.grid(alpha=.3)
            if r_ == 0: a.set_title(f"guess share {int(g*100)} %" + ("  (current code)" if g == 0.8 else "  (pure measurement)" if g == 0 else ""))
            if c == 0: a.set_ylabel(f"J{j+1} speed [deg/s]")
            if r_ == 2: a.set_xlabel("time [s]")
    ax[0, 0].legend(fontsize=7)
    fig.suptitle("Filter speed with different shares of the command guess", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(outdir, "14_guess_sweep_speed.png"), dpi=95); plt.close(fig)


if __name__ == "__main__":
    main()
