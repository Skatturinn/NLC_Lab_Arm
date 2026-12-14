#!/usr/bin/env python3
"""raw_ekf.py LOG OUTDIR : reference EKF on RAW BNO055 data (ACCGYRO firmware) + encoders. PROPOSAL, offline.

State x (33):
  th[5]   joint angles J1..J5 [deg]            w[5]  joint speeds [deg/s]
  bg[9]   gyro bias per chip (arm, fore, wrist) in the chip frame [deg/s]
  sg[3]   gyro scale error per chip (gyro reads (1+sg) * true)
  ba[9]   accelerometer bias per chip, chip frame [m/s^2]
  tilt[2] base frame tilt from true vertical, small angles about base X, Y [deg]
  k2      J2 link gain: the J2 LINK turns (1+k2) times what the J2 encoder reports (compliance/sag, ~6-8 %).
          th[1] is the true link angle; the J2 encoder reads th[1] / (1+k2).
Model: constant speed (acceleration noise q_acc); biases, scales and tilt are slow random walks.
Measurements, each compared with forward kinematics of the state at the moment the reading was TAKEN
(state extrapolated back by its age at constant speed, as in ArmKF):
  gyro  chip c : (1+sg_c) * R_c(th)^T * omega_link_c(th, w) + bg_c
  accel chip c : g * R_c(th)^T * up(tilt) + ba_c            (a resting accelerometer reads +g upward)
  encoder j    : th_j                                       (encoder readings are ENC_LAG old when they arrive)
R_c = link rotation(th) * measured mounting (kImuMount). Jacobians: numerical in th, exact in the rest.
No magnetometer, no heading: gravity fixes tilt, the gyro gives speed, the encoders pin everything.

Scores (encoders = truth): tracking error, error inside simulated 1 s encoder outages, and the same filter
with the IMUs switched off (encoders only).
"""
import sys, os, time
import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(__file__))
from mount_compare import MEASURED

D2R = np.pi / 180
G = 9.81
CHIPS = ["arm", "fore", "wrist"]


def qmat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def rz(d):
    c, s = np.cos(d * D2R), np.sin(d * D2R); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rmy(d):  # rotation by d about -Y
    c, s = np.cos(d * D2R), np.sin(d * D2R); return np.array([[c, 0, -s], [0, 1.0, 0], [s, 0, c]])


M = {c: qmat(MEASURED[c]) for c in CHIPS}
Zb = np.array([0, 0, 1.0]); mY = np.array([0, -1.0, 0])


def fk(th):
    """chip rotations R_c (chip -> base) and joint axes in the base frame"""
    R1 = rz(th[0]); Ra = R1 @ rmy(th[1]); Rf = Ra @ rmy(th[2]); R4 = Rf @ rmy(th[3]); Rw = R4 @ rz(th[4])
    axes = [Zb, R1 @ mY, Ra @ mY, Rf @ mY, R4 @ Zb]
    return {"arm": Ra @ M["arm"], "fore": Rf @ M["fore"], "wrist": Rw @ M["wrist"]}, axes


NJ = {"arm": 2, "fore": 3, "wrist": 5}        # joints below each chip
I_TH, I_W, I_BG, I_SG, I_BA, I_TL, I_K2 = 0, 5, 10, 19, 22, 31, 33
N = 34


def up_vec(tl):
    rx, ry = tl * D2R
    return np.array([ry, -rx, 1.0]) / np.sqrt(1 + rx*rx + ry*ry)


def h_imu(x, chips=CHIPS):
    """predicted [gyro(3), accel(3)] per chip"""
    th, w = x[I_TH:I_TH+5], x[I_W:I_W+5]
    R, axes = fk(th)
    up = up_vec(x[I_TL:I_TL+2])
    out = []
    for k, c in enumerate(chips):
        ci = CHIPS.index(c)
        om = sum(axes[j] * w[j] for j in range(NJ[c]))
        g = (1 + x[I_SG+ci]) * (R[c].T @ om) + x[I_BG+3*ci:I_BG+3*ci+3]
        a = G * (R[c].T @ up) + x[I_BA+3*ci:I_BA+3*ci+3]
        out += [g, a]
    return np.concatenate(out)


def jac(x, chips=CHIPS):
    """numerical Jacobian (central differences) - small and cheap enough here"""
    m = len(chips) * 6
    H = np.zeros((m, N)); y0 = h_imu(x, chips)
    for i in list(range(0, 10)) + [I_SG + CHIPS.index(c) for c in chips] + [I_TL, I_TL+1]:
        e = 1e-3 if i < 10 or i >= I_TL else 1e-4
        xp = x.copy(); xp[i] += e; xm = x.copy(); xm[i] -= e
        H[:, i] = (h_imu(xp, chips) - h_imu(xm, chips)) / (2 * e)
    for k, c in enumerate(chips):          # biases enter linearly
        ci = CHIPS.index(c)
        H[6*k:6*k+3, I_BG+3*ci:I_BG+3*ci+3] = np.eye(3)
        H[6*k+3:6*k+6, I_BA+3*ci:I_BA+3*ci+3] = np.eye(3)
    return H, y0


class RawEKF:
    def __init__(self, p):
        self.p = p
        self.x = np.zeros(N); self.P = np.zeros((N, N))

    def init(self, enc, calib=None):
        """calib: stored per-chip calibration {chip: {ba, sg}} (raw_mount_fit.py); None = learn from zero"""
        p = self.p
        self.x[:] = 0; self.x[I_TH:I_TH+5] = enc[:5]
        ba0, sg0 = p['ba0'], p['sg0']
        if calib:
            for k, c in enumerate(CHIPS):
                self.x[I_BA+3*k:I_BA+3*k+3] = calib[c]['ba']; self.x[I_SG+k] = calib[c]['sg']
            ba0, sg0 = p['ba0_cal'], p['sg0_cal']
        d = np.r_[[0.1]*5, [1.0]*5, [p['bg0']**2]*9, [sg0**2]*3, [ba0**2]*9, [p['tl0']**2]*2, [p['k20']**2]]
        if calib and 'k2' in calib: self.x[I_K2] = calib['k2']
        self.P = np.diag(d)

    def predict(self, dt):
        if dt <= 0: return
        p = self.p
        F = np.eye(N); F[I_TH:I_TH+5, I_W:I_W+5] = np.eye(5) * dt
        self.x = F @ self.x
        Q = np.zeros((N, N))
        q = p['q_acc']
        for j in range(5):
            i, k = I_TH + j, I_W + j
            Q[i, i] = q * dt**3 / 3; Q[i, k] = Q[k, i] = q * dt**2 / 2; Q[k, k] = q * dt
        for i in range(I_BG, I_BG+9): Q[i, i] = p['q_bg'] * dt
        for i in range(I_SG, I_SG+3): Q[i, i] = p['q_sg'] * dt
        for i in range(I_BA, I_BA+9): Q[i, i] = p['q_ba'] * dt
        for i in range(I_TL, I_TL+2): Q[i, i] = p['q_tl'] * dt
        Q[I_K2, I_K2] = p['q_k2'] * dt
        self.P = F @ self.P @ F.T + Q

    def _update(self, H, innov, Rm):
        S = H @ self.P @ H.T + Rm
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ innov
        IKH = np.eye(N) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T     # Joseph form: stays symmetric / positive
        return innov @ np.linalg.solve(S, innov)          # NIS, for gating / checks

    def update_imu(self, z, age):
        """z: [gyro_arm, acc_arm, gyro_fore, acc_fore, gyro_wrist, acc_wrist] (18), taken `age` s ago"""
        p = self.p
        xb = self.x.copy(); xb[I_TH:I_TH+5] -= age * xb[I_W:I_W+5]      # state when the reading was taken
        H, y0 = jac(xb)
        H[:, I_W:I_W+5] -= age * H[:, I_TH:I_TH+5]                      # d(th - age*w)/dw
        speed = np.max(np.abs(self.x[I_W:I_W+5]))
        sa = p['r_acc'] * (1 + p['acc_motion'] * speed)                  # trust gravity less while moving
        Rm = np.diag(np.tile(np.r_[[p['r_gyro']**2]*3, [sa**2]*3], 3) + np.tile(np.r_[[0]*3, [0]*3], 3))
        innov = z - y0
        nis = innov @ np.linalg.solve(H @ self.P @ H.T + Rm, innov)
        if nis > p['nis_gate']:                                          # chi-square gate (18 dof)
            return False
        self._update(H, innov, Rm)
        return True

    def enc_pred(self, age):
        """what the encoders should read for the moment `age` s ago (J2 encoder = link / (1+k2))"""
        th = (self.x[I_TH:I_TH+5] - age * self.x[I_W:I_W+5]).copy()
        th[1] /= (1 + self.x[I_K2])
        return th

    def update_enc(self, enc, age):
        H = np.zeros((5, N)); H[:, I_TH:I_TH+5] = np.eye(5); H[:, I_W:I_W+5] = -age * np.eye(5)
        g = 1 + self.x[I_K2]; th2 = self.x[I_TH+1] - age * self.x[I_W+1]
        H[1, I_TH+1] = 1 / g; H[1, I_W+1] = -age / g; H[1, I_K2] = -th2 / g**2
        innov = enc[:5] - self.enc_pred(age)
        self._update(H, innov, np.eye(5) * self.p['r_enc'])


DEFAULT = dict(q_acc=3e5, q_bg=1e-3, q_sg=1e-7, q_ba=1e-4, q_tl=1e-6, bg0=0.5, sg0=0.05, ba0=0.5, tl0=2.0,
               r_gyro=1.5, r_acc=0.5, acc_motion=0.05, r_enc=0.05, enc_lag=0.020, imu_lag=0.005, nis_gate=200.0,
               ba0_cal=0.15, sg0_cal=0.01, k20=0.05, q_k2=1e-6)
CALIB = None   # set by main: stored chip calibration (mountings, accel bias, gyro scale)


def load(log):
    d = pd.read_csv(log)
    d = d[(d.phase >= 1) & (d.esp_ms > 0)].reset_index(drop=True)
    return d


def run(d, p, use_imu=True, gap=None):
    """causal replay over log rows; returns per-row estimate, per-row flags"""
    f = RawEKF(p)
    t = d.t_ms.values / 1000
    et = d.enc_t_ms.values / 1000; it = d.imu_t_ms.values / 1000; esp = d.esp_ms.values
    E = np.column_stack([d[f"enc{j}"].values for j in range(1, 6)])
    Z = np.column_stack([np.column_stack([d[f"gyro_{c}_{a}"].values for a in "xyz"] + [d[f"acc_{c}_{a}"].values for a in "xyz"])
                         for c in CHIPS])
    th = np.zeros((len(d), 5)); om = np.zeros((len(d), 5)); used_enc = np.zeros(len(d), bool); ingap = np.zeros(len(d), bool)
    pre = np.full((len(d), 5), np.nan)      # estimate of the angle at the moment of each new encoder reading, before using it
    f.init(E[0], CALIB); last_t = t[0]; last_et = et[0]; last_esp = esp[0]; rej = 0; nimu = 0
    for i in range(len(d)):
        f.predict(t[i] - last_t); last_t = t[i]
        if use_imu and esp[i] != last_esp:
            last_esp = esp[i]; nimu += 1
            if not f.update_imu(Z[i], max(0.0, t[i] - it[i] + p['imu_lag'])): rej += 1
        if et[i] != last_et:
            last_et = et[i]
            age = max(0.0, t[i] - et[i] + p['enc_lag'])
            pre[i] = f.enc_pred(age)
            g = gap is not None and ((t[i] - t[0] + gap[2]) % gap[0]) < gap[1]
            ingap[i] = g
            if not g:
                f.update_enc(E[i], age); used_enc[i] = True
        th[i] = f.x[I_TH:I_TH+5]; om[i] = f.x[I_W:I_W+5]
    return dict(th=th, om=om, pre=pre, gap=ingap, used=used_enc, rej=rej, nimu=nimu, x=f.x, P=f.P)


def score(d, p, use_imu):
    E = np.column_stack([d[f"enc{j}"].values for j in range(1, 6)])
    t = d.t_ms.values / 1000
    k = 20
    mov = np.zeros(len(d), bool); mov[k:] = np.any(np.abs(E[k:] - E[:-k]) > 0.3, axis=1)
    r = run(d, p, use_imu)
    newenc = ~np.isnan(r['pre'][:, 0])
    track = np.sqrt(np.nanmean((r['pre'] - E)[newenc & mov] ** 2))
    errs = []; worst = 0; per = []
    for ph in (0.0, 2.5):
        g = run(d, p, use_imu, gap=(5.0, 1.0, ph))
        m = g['gap'] & mov
        e = (g['pre'] - E)[m]; errs.append(e); worst = max(worst, np.nanmax(np.abs((g['pre'] - E)[g['gap']])))
    e = np.vstack(errs)
    return dict(track=track, outage=np.sqrt(np.nanmean(e**2)), worst=worst, per=np.sqrt(np.nanmean(e**2, axis=0)),
                rej=r['rej'], nimu=r['nimu'], x=r['x'])


if __name__ == "__main__":
    log, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    d = load(log)
    p = dict(DEFAULT)
    cal_path = None
    for a in sys.argv[3:]:
        k, v = a.split("=")
        if k == "calib": cal_path = v
        else: p[k] = float(v)
    if cal_path:
        CALIB = np.load(cal_path, allow_pickle=True).item()
        for c in CHIPS: M[c] = qmat(CALIB[c]['q'])
    t0 = time.time()
    lines = [f"{os.path.basename(log)}: raw-sensor EKF replay, {'CALIBRATED start (' + cal_path + ')' if cal_path else 'cold start (learns biases from zero)'}  ({' '.join(f'{k}={v:g}' for k, v in p.items())})",
             f"{'filter':22s} {'track':>7} {'outage':>7} {'worst':>6}   outage J1..J5          IMU packets rejected"]
    for name, ui in (("encoders only", False), ("raw IMU EKF", True)):
        s = score(d, p, ui)
        lines.append(f"{name:22s} {s['track']:7.3f} {s['outage']:7.3f} {s['worst']:6.2f}   " +
                     " ".join(f"{v:5.2f}" for v in s['per']) + (f"   {s['rej']}/{s['nimu']}" if ui else ""))
        if ui: xs = s['x']
    lines.append("")
    lines.append("learned (end of run, no outages): gyro bias [deg/s] " +
                 "  ".join(f"{c} {np.round(xs[I_BG+3*k:I_BG+3*k+3], 2)}" for k, c in enumerate(CHIPS)))
    lines.append("  gyro scale error " + "  ".join(f"{c} {xs[I_SG+k]:+.3f}" for k, c in enumerate(CHIPS)) +
                 "   accel bias [m/s^2] " + "  ".join(f"{c} {np.round(xs[I_BA+3*k:I_BA+3*k+3], 2)}" for k, c in enumerate(CHIPS)) +
                 f"   base tilt {np.round(xs[I_TL:I_TL+2], 2)} deg   J2 link gain {1 + xs[I_K2]:.3f}")
    lines.append(f"({time.time()-t0:.0f} s)")
    txt = "\n".join(lines); print(txt)
    open(os.path.join(out, "raw_ekf.txt"), "w").write(txt + "\n")
