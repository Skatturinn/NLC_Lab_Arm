#!/usr/bin/env python3
"""speed_test.py - offline test: how should the filter get joint SPEED?

Replays logged encoder + IMU joint angles (J1..J5) through three filter versions, one joint at a time
(the 17-state ArmKF splits exactly into independent [angle, speed, IMU offset] filters per joint):

  A  current proposal: speed <- 0.2*speed + 0.8*u every 10 ms (u = assumed speed from the move command),
     IMU angle used every 10 ms step even when no new packet arrived (each packet counted twice).
  B  constant-velocity model, encoders only (speed comes from how the encoder angle changes).
  C  constant-velocity model, encoders + IMU angles, each IMU packet used once.

Also looks at the raw speeds you get by simply differencing each sensor:
  encoder difference every 50 ms, IMU joint-angle difference every 20 ms.

Reference speed ("truth" for this test): centred difference of the encoders over +-50 ms, computed after the
fact (it sees the future, so no real-time filter can have it). It cannot see table shake (encoders don't).

Usage: speed_test.py OUTDIR LOG.csv [LOG.csv ...]
"""
import csv, sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

DT = 0.01
R_ENC, R_IMU, GATE = 0.01, 0.15, 5.0
P_BIAS0, Q_BIAS = 0.1, 1e-3
V_MAX_AT_SPEED10 = 10 / 100 * 160.0   # deg/s, the formula in RobotInterface for speed 10


def load(path):
    rows = list(csv.DictReader(open(path)))
    if "phase" in rows[0]:                       # live_kf logs: keep from the first pass on (after the tare)
        rows = [r for r in rows if r["phase"] in ("1", "2", "3", "99")]
    t = np.array([float(r["t"]) for r in rows])
    e = np.array([[float(r[f"enc{j}"]) for j in range(1, 6)] for r in rows])
    m = np.array([[float(r[f"imu{j}"]) for j in range(1, 6)] for r in rows])
    # Encoders arrive every 5th 10 ms row (20 Hz): pick the row phase where the value changes most often.
    ch = np.any(np.diff(e, axis=0) != 0, axis=1)
    off = int(np.argmax([ch[o::5].sum() for o in range(5)])) + 1
    enc_new = np.zeros(len(t), bool); enc_new[off::5] = True
    # IMU packets arrive every 20 ms: a row is a new packet when any J1..J5 IMU angle changed.
    imu_new = np.r_[True, np.any(np.diff(m, axis=0) != 0, axis=1)]
    return t, e, m, enc_new, imu_new


def reference_speed(t, e, enc_new):
    ti, ei = t[enc_new], e[enc_new]
    v = np.zeros_like(ei)
    v[1:-1] = (ei[2:] - ei[:-2]) / (ti[2:, None] - ti[:-2, None])
    return np.column_stack([np.interp(t, ti, v[:, j]) for j in range(5)])


def moves(t, e):
    """Move segments (start, end index) from the encoders; target = encoder angle once the move ends."""
    mov = np.zeros(len(t), bool)
    mov[10:] = np.any(np.abs(e[10:] - e[:-10]) > 0.3, axis=1)
    segs, i = [], 0
    while i < len(t):
        if mov[i]:
            s = i
            while i < len(t) and mov[i]: i += 1
            segs.append((max(0, s - 10), min(len(t) - 1, i)))
        i += 1
    return mov, segs


def assumed_u(t, e, segs, theta_est_fn=None):
    """Per-row command target (NaN when no move is active), reconstructed from where each move ended."""
    tgt = np.full_like(e, np.nan)
    for s, f in segs:
        tgt[s:f + 1] = e[min(len(t) - 1, f + 20)]
    return tgt


def kf_joint(t, z_enc, z_imu, enc_new, imu_new, variant, q_a=None, target=None, enc_ok=None):
    """One joint. state [theta, omega, b]. Returns theta, omega arrays."""
    n = len(t)
    x = np.array([z_enc[0], 0.0, 0.0])
    P = np.diag([0.1, 0.1, P_BIAS0])
    F = np.array([[1, DT, 0], [0, 1, 0], [0, 0, 1]], float)
    if variant == "A":
        Q = np.diag([0.05, 0.05, Q_BIAS])
    else:
        Q = np.zeros((3, 3))
        Q[:2, :2] = q_a * np.array([[DT**4 / 4, DT**3 / 2], [DT**3 / 2, DT**2]])
        Q[2, 2] = Q_BIAS
    use_imu = variant in ("A", "C")
    th, om = np.zeros(n), np.zeros(n)
    for i in range(n):
        if variant == "A":
            u = 0.0
            if target is not None and not np.isnan(target[i]):
                err = target[i] - x[0]
                if abs(err) > 1.0:
                    # max error over all joints decides the time; approximated per joint by the caller's scale
                    u = target.scale[i] * err
            x[1] = 0.2 * x[1] + 0.8 * u
        x = F @ x
        P = F @ P @ F.T + Q
        if enc_new[i] and (enc_ok is None or enc_ok[i]):
            S = P[0, 0] + R_ENC
            K = P[:, 0] / S
            x = x + K * (z_enc[i] - x[0])
            P = P - np.outer(K, P[0, :])
        if use_imu and (variant == "A" or imu_new[i]):
            H = np.array([1.0, 0.0, 1.0])
            S = H @ P @ H + R_IMU
            nu = (z_imu[i] - (x[0] + x[2]) + 180) % 360 - 180
            if abs(nu) <= max(GATE, 3 * np.sqrt(S)):
                K = P @ H / S
                x = x + K * nu
                P = P - np.outer(K, H @ P)
        th[i], om[i] = x[0], x[1]
    return th, om


class Target(np.ndarray):
    pass


def run_variants(t, e, m, enc_new, imu_new, q_b, q_c, enc_ok=None):
    mov, segs = moves(t, e)
    tgt = assumed_u(t, e, segs)
    # RobotInterface: u_i = e_i / T with T = max|e| / v_max, i.e. u_i = e_i * v_max / max|e|.
    # max|e| is over all joints, measured from the filter; use the encoder-based remaining error as stand-in.
    rem = np.abs(np.nan_to_num(tgt - e, nan=0.0)).max(axis=1)
    scale = np.where(rem > 1.0, V_MAX_AT_SPEED10 / np.maximum(rem, 1e-9), 0.0)
    out = {}
    for v, qa in (("A", None), ("B", q_b), ("C", q_c)):
        TH, OM = np.zeros_like(e), np.zeros_like(e)
        for j in range(5):
            tj = tgt[:, j].view(Target); tj.scale = scale
            TH[:, j], OM[:, j] = kf_joint(t, e[:, j], m[:, j], enc_new, imu_new, v, qa, tj, enc_ok)
        out[v] = (TH, OM)
    return out, mov, segs


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else float("nan")


def lag_ms(est, ref, mask):
    best, bl = -1e18, 0
    for L in range(-30, 31):          # +-300 ms
        a = np.roll(est, -L)
        c = np.sum((a * ref)[mask][40:-40])
        if c > best: best, bl = c, L
    return bl * 10


def main():
    outdir = sys.argv[1]; os.makedirs(outdir, exist_ok=True)
    logs = sys.argv[2:]
    data = [load(p) for p in logs]
    rep = []
    P = rep.append

    # ---- raw speeds by differencing each sensor (point 6 / point 8) --------------------------------
    P("=== Raw speed by differencing (deg/s), all logs ===")
    P("noise = rms while the arm is still; err = rms vs reference while moving")
    for name in ("encoder diff / 50 ms", "IMU diff / 20 ms"):
        still_all, mov_all = [], []
        for (t, e, m, en, inn) in data:
            ref = reference_speed(t, e, en)
            mov, _ = moves(t, e)
            if name.startswith("enc"):
                idx = np.where(en)[0]; z = e
            else:
                idx = np.where(inn)[0]; z = m
            d = np.zeros_like(z)
            dv = np.diff(z[idx], axis=0) / np.diff(t[idx])[:, None]
            for k in range(1, len(idx)):
                d[idx[k - 1] + 1: idx[k] + 1] = dv[k - 1]
            still = ~mov; still[:50] = False
            still_all.append((d - 0)[still]); mov_all.append((d - ref)[mov])
        s = np.vstack(still_all); mv = np.vstack(mov_all)
        P(f"  {name:22s} noise J1..J5: " + " ".join(f"{rms(s[:, j]):6.2f}" for j in range(5))
          + "   err J1..J5: " + " ".join(f"{rms(mv[:, j]):6.2f}" for j in range(5)))

    # ---- IMU vs encoder timing ------------------------------------------------------------------------
    P("\n=== Does the IMU angle lead or lag the encoder angle? (cross-correlation of their speeds) ===")
    for li, (t, e, m, en, inn) in enumerate(data):
        ref = reference_speed(t, e, en)
        mov, _ = moves(t, e)
        mi = np.column_stack([np.gradient(np.convolve(m[:, j], np.ones(5) / 5, "same"), DT) for j in range(5)])
        P(f"  log {li + 1}: IMU lag vs encoder [ms] J1..J5: " + " ".join(f"{lag_ms(mi[:, j], ref[:, j], mov):5d}" for j in range(5))
          + "   (negative = IMU is ahead)")

    # ---- tune q_a on log 1, test on the rest ---------------------------------------------------------
    grid = [1e2, 3e2, 1e3, 3e3, 1e4, 3e4, 1e5]
    t, e, m, en, inn = data[0]
    ref = reference_speed(t, e, en); mov, _ = moves(t, e)
    def score(v, qa):
        TH, OM = np.zeros_like(e), np.zeros_like(e)
        for j in range(5):
            TH[:, j], OM[:, j] = kf_joint(t, e[:, j], m[:, j], en, inn, v, qa)
        return rms((OM - ref)[mov])
    P("\n=== Tuning the acceleration noise q_a [deg^2/s^3] on log 1 only (speed rms while moving) ===")
    best = {}
    for v in ("B", "C"):
        sc = [(score(v, qa), qa) for qa in grid]
        P(f"  {v}: " + "  ".join(f"{qa:.0e}->{s:.2f}" for s, qa in sc))
        best[v] = min(sc)[1]
    P(f"  chosen: B q_a={best['B']:.0e}, C q_a={best['C']:.0e}")

    # ---- main comparison ----------------------------------------------------------------------------
    P("\n=== Filter comparison (logs 2.. are held out; log 1 was used to pick q_a) ===")
    P("speed err = rms vs reference while moving (deg/s); still = rms speed while still (should be 0)")
    P("angle err = rms vs encoder angle (deg); lag = delay of the speed vs reference (ms)")
    results = []
    for li, (t, e, m, en, inn) in enumerate(data):
        ref = reference_speed(t, e, en)
        out, mov, segs = run_variants(t, e, m, en, inn, best["B"], best["C"])
        still = ~mov; still[:50] = False
        P(f"\n  log {li + 1}: {os.path.basename(logs[li])}  ({t[-1] - t[0]:.0f} s, moving {mov.mean() * 100:.0f}%)")
        for v, lab in (("A", "A current (0.8*assumed)"), ("B", "B const-vel, enc only"), ("C", "C const-vel, enc+IMU")):
            TH, OM = out[v]
            se = [rms((OM - ref)[mov][:, j]) for j in range(5)]
            ss = [rms(OM[still][:, j]) for j in range(5)]
            ae = [rms((TH - e)[mov][:, j]) for j in range(5)]
            lg = [lag_ms(OM[:, j], ref[:, j], mov) for j in range(5)]
            P(f"    {lab:26s} speed err {np.mean(se):5.2f} (J: " + " ".join(f"{x:.2f}" for x in se) + ")"
              f"  still {np.mean(ss):5.2f}  angle err {np.mean(ae):5.3f}  lag {np.median(lg):4.0f}")
            results.append((li, v, np.mean(se), np.mean(ss), np.mean(ae), np.median(lg)))
        if li == 0:
            plot_main(outdir, t, e, m, ref, out, mov, segs)

    # ---- 1 s encoder outage while moving ------------------------------------------------------------
    P("\n=== 1 s with no encoder readings while moving (log 1), worst error during + 0.5 s after ===")
    t, e, m, en, inn = data[0]
    ref = reference_speed(t, e, en); mov, segs = moves(t, e)
    s0 = segs[len(segs) // 2][0] + 30
    ok = np.ones(len(t), bool); ok[s0:s0 + 100] = False
    out, _, _ = run_variants(t, e, m, en, inn, best["B"], best["C"], enc_ok=ok)
    w = slice(s0, s0 + 150)
    for v in ("A", "B", "C"):
        TH, OM = out[v]
        P(f"    {v}: angle {np.abs(TH - e)[w].max():6.2f} deg   speed {np.abs(OM - ref)[w].max():6.2f} deg/s")
    plot_outage(outdir, t, e, ref, out, s0)

    open(os.path.join(outdir, "speed_report.txt"), "w").write("\n".join(rep) + "\n")
    print("\n".join(rep))


COL = {"A": "#d95f02", "B": "#7570b3", "C": "#1b9e77"}
LAB = {"A": "A: current (80% assumed speed)", "B": "B: const-velocity, encoders only", "C": "C: const-velocity, encoders + IMU"}


def plot_main(outdir, t, e, m, ref, out, mov, segs):
    # pick the joint and move with the largest speed
    j = int(np.argmax(np.abs(ref).max(axis=0)))
    k = int(np.argmax([np.abs(ref[s:f, j]).max() for s, f in segs]))
    s, f = segs[k]; w = slice(max(0, s - 80), min(len(t), f + 150))
    fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    ax[0].plot(t[w], ref[w, j], "k", lw=2.5, alpha=.35, label="reference (encoder, centred, after the fact)")
    for v in ("A", "B", "C"):
        ax[0].plot(t[w], out[v][1][w, j], color=COL[v], lw=1.4, label=LAB[v])
    ax[0].set_ylabel(f"J{j + 1} speed [deg/s]"); ax[0].legend(fontsize=8, loc="best"); ax[0].grid(alpha=.3)
    ax[0].set_title(f"Joint speed during one move (J{j + 1}, log 1)")
    ax[1].plot(t[w], e[w, j], "k", lw=2.5, alpha=.35, label="encoder")
    ax[1].plot(t[w], m[w, j], color="#666", lw=0.8, label="IMU joint angle (raw)")
    for v in ("A", "B", "C"):
        ax[1].plot(t[w], out[v][0][w, j], color=COL[v], lw=1.2, label=LAB[v])
    ax[1].set_ylabel(f"J{j + 1} angle [deg]"); ax[1].set_xlabel("time [s]"); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "6_speed_one_move.png"), dpi=110); plt.close(fig)


def plot_outage(outdir, t, e, ref, out, s0):
    j = int(np.argmax(np.abs(ref[s0:s0 + 100]).max(axis=0)))
    w = slice(max(0, s0 - 100), min(len(t), s0 + 250))
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for a in ax: a.axvspan(t[s0], t[s0 + 99], color="#ccc", alpha=.5, label="no encoder readings")
    ax[0].plot(t[w], e[w, j], "k", lw=2.5, alpha=.35, label="encoder (not given to filters in grey)")
    ax[1].plot(t[w], ref[w, j], "k", lw=2.5, alpha=.35, label="reference speed")
    for v in ("A", "B", "C"):
        ax[0].plot(t[w], out[v][0][w, j], color=COL[v], lw=1.3, label=LAB[v])
        ax[1].plot(t[w], out[v][1][w, j], color=COL[v], lw=1.3, label=LAB[v])
    ax[0].set_ylabel(f"J{j + 1} angle [deg]"); ax[1].set_ylabel(f"J{j + 1} speed [deg/s]"); ax[1].set_xlabel("time [s]")
    ax[0].set_title("1 s encoder outage while moving (log 1)")
    for a in ax: a.legend(fontsize=8); a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "7_speed_encoder_outage.png"), dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
