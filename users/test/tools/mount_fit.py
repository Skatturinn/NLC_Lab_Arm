#!/usr/bin/env python3
"""mount_fit.py LOG OUTDIR [--max-step N] [--j2-gain] : fit each IMU's true mounting from held poses.

Model (same conventions as ImuJoints.hpp, Hamilton product, w x y z):
  M_k      mounting, sensor -> base frame at home (kImuMount[k] in RobotInterface.hpp)
  L_k(th)  link rotation from the encoders (LinkArm / LinkForearm / LinkWrist, base = identity)
  q_k      raw BNO055 quaternion, sensor -> BNO world (world Z = up, set by gravity)
Gravity seen by sensor k:   g_s = (L_k M_k)^-1 * g_base * (L_k M_k)
  measured from the quaternion tilt: g_s = q_k^-1 * (0,0,-1) * q_k   (or the BNO gravity vector if logged)
Only the TILT part of the BNO output is used: it is set by the accelerometer, so the fit does not depend on
the magnetometer or on heading drift.

Unknowns: a small correction c_k (rotation vector, base frame) per moving IMU: M_k = exp(c_k) * M_k0, and the
tilt of the base on the floor (g_base = T * (0,0,-1)). Optional: J2 gain (link angle = gain * encoder) for sag.
Base IMU: only its tilt is observable (it never moves); its heading mounting is kept.

Held poses: last 1.5 s of each step with the encoders steady. Poses that repeat are split train/test
(first visit trains, second visit tests), so the reported test error is on poses the fit never saw.
"""
import sys, os, argparse
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

D2R = np.pi / 180


def mul(a, b):
    a = np.atleast_2d(a); b = np.atleast_2d(b)
    w1, x1, y1, z1 = a.T; w2, x2, y2, z2 = b.T
    return np.stack([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2], axis=1)


def conj(q): return np.atleast_2d(q) * np.array([1, -1, -1, -1])
def rot(q, v):
    v = np.atleast_2d(v); p = np.column_stack([np.zeros(len(v)), v])
    return mul(mul(q, p), conj(q))[:, 1:]
def axang(axis, deg):
    h = np.asarray(deg, float) * D2R / 2
    return np.column_stack([np.cos(h), axis[0]*np.sin(h), axis[1]*np.sin(h), axis[2]*np.sin(h)])
def expq(r):  # rotation vector [rad] -> quaternion
    r = np.asarray(r, float); a = np.linalg.norm(r)
    if a < 1e-12: return np.array([[1.0, 0, 0, 0]])
    return np.array([[np.cos(a/2), *(np.sin(a/2) * r / a)]])
def qangle(q): return 2 * np.degrees(np.arccos(np.clip(np.abs(np.atleast_2d(q)[:, 0]), 0, 1)))


Z = np.array([0, 0, 1.0]); mY = np.array([0, -1.0, 0]); DOWN = np.array([0, 0, -1.0])
NAMES = ["arm", "wrist", "base", "fore"]
# NOMINAL 90-degree mountings (the starting point the fit corrects; measured values are now in kImuMount)
M0 = {"arm": [0.0, 1.0, 0.0, 0.0], "wrist": [0.0, 0.0, 0.7071, 0.7071],
      "base": [0.5, 0.5, -0.5, -0.5], "fore": [0.5, 0.5, -0.5, 0.5]}
M0 = {k: np.array([v]) / np.linalg.norm(v) for k, v in M0.items()}


def links(e, j2_gain=1.0):
    e = e.copy(); e[:, 1] = e[:, 1] * j2_gain
    arm = mul(axang(Z, e[:, 0]), axang(mY, e[:, 1]))
    fore = mul(arm, axang(mY, e[:, 2]))
    wrist = mul(mul(fore, axang(mY, e[:, 3])), axang(Z, e[:, 4]))
    return {"base": np.tile([1.0, 0, 0, 0], (len(e), 1)), "arm": arm, "fore": fore, "wrist": wrist}


def held_poses(d, max_step):
    t = d.t_ms.values / 1000
    e = np.column_stack([d[f"enc{j}"].values for j in range(1, 7)])
    out = []
    for s in np.unique(d.step.values):
        if s > max_step: continue
        idx = np.where(d.step.values == s)[0]
        if len(idx) < 150: continue
        sel = idx[t[idx] >= t[idx[-1]] - 1.5]
        if np.ptp(e[sel, :5], axis=0).max() > 0.3: continue    # not steady
        p = dict(step=s, enc=e[sel].mean(axis=0))
        # direction each joint last moved before this hold (+1 / -1, 0 if it has not moved): the side its backlash is on
        dirs = np.zeros(6)
        for j in range(6):
            moved = np.where(np.abs(e[:sel[0], j] - p["enc"][j]) > 0.5)[0]
            if len(moved): dirs[j] = np.sign(p["enc"][j] - e[moved[-1], j])
        p["dir"] = dirs
        for n in NAMES:
            q = np.column_stack([d[f"raw_{n}_{c}"].values[sel] for c in "wxyz"])
            q /= np.linalg.norm(q, axis=1, keepdims=True)
            g = rot(conj(q), DOWN)                               # gravity direction in the sensor frame
            if f"grav_{n}_x" in d:                               # BNO gravity vector, if the log has it
                gv = np.column_stack([d[f"grav_{n}_{c}"].values[sel] for c in "xyz"])
                if np.all(np.isfinite(gv)) and np.linalg.norm(gv.mean(0)) > 5: p[n + "_gv"] = gv.mean(0) / np.linalg.norm(gv.mean(0))
            g = g.mean(0); p[n] = g / np.linalg.norm(g)
            if n + "_gv" in p:   # BNO gravity vector reads +g 'up' in its convention: flip to match, keep the angle as a check
                if p[n + "_gv"] @ p[n] < 0: p[n + "_gv"] = -p[n + "_gv"]
                p[n + "_gq"] = np.degrees(np.arccos(np.clip(p[n + "_gv"] @ p[n], -1, 1)))
            p[n + "_q"] = q
        out.append(p)
    return out


def split(poses):
    seen = {}; train, test = [], []
    for i, p in enumerate(poses):
        key = tuple(np.round(p["enc"][:5] / 5) * 5)
        if key in seen: test.append(i)
        else: seen[key] = i; train.append(i)
    return train, test


MOVING = ["arm", "fore", "wrist"]
USE_GRAV = False


BACKLASH = False
BL_JOINTS = [1, 2, 3]          # J2, J3, J4 (0-based): their axes are horizontal, so gravity shows their backlash


def nparams(fit_gain):
    return 11 + (1 if fit_gain else 0) + (len(BL_JOINTS) if BACKLASH else 0)


def unpack(x, fit_gain):
    T = expq([x[0], x[1], 0.0])
    C = {n: expq(x[2 + 3*i: 5 + 3*i]) for i, n in enumerate(MOVING)}
    k = 11
    gain = 1.0
    if fit_gain: gain = x[k]; k += 1
    bl = np.zeros(6)
    if BACKLASH:
        for i, j in enumerate(BL_JOINTS): bl[j] = x[k + i]
    return T, C, (gain, bl)


def predict(poses, idx, T, C, gain, src="q"):
    g, bl = gain if isinstance(gain, tuple) else (gain, np.zeros(6))
    # link angle = encoder + half the backlash on the side the joint last moved toward (bl = half-width) 
    E = np.array([poses[i]["enc"] + bl * poses[i]["dir"] for i in idx])
    L = links(E, g); gb = rot(T, DOWN)[0]
    res = {}
    for n in MOVING:
        M = mul(C[n], M0[n])
        LM = mul(L[n], np.repeat(M, len(idx), 0))
        pred = rot(conj(LM), np.tile(gb, (len(idx), 1)))
        meas = np.array([poses[i].get(n + "_gv", poses[i][n]) if USE_GRAV else poses[i][n] for i in idx])
        res[n] = (pred, meas)
    return res, gb


def resid(x, poses, idx, fit_gain):
    T, C, gain = unpack(x, fit_gain)
    res, _ = predict(poses, idx, T, C, gain)
    return np.concatenate([(p - m).ravel() for p, m in res.values()])


def ang_err(p, m):
    return np.degrees(np.arccos(np.clip(np.sum(p * m, axis=1), -1, 1)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log"); ap.add_argument("outdir")
    ap.add_argument("--max-step", type=int, default=10**9)
    ap.add_argument("--j2-gain", action="store_true", help="also fit a J2 gain (link = gain * encoder) for sag")
    ap.add_argument("--use-gravity", action="store_true", help="fit to the logged BNO gravity vector instead of the quaternion tilt")
    ap.add_argument("--backlash", action="store_true", help="also fit J2/J3/J4 backlash (link = encoder +- b, side = last move direction)")
    a = ap.parse_args()
    global USE_GRAV, BACKLASH; USE_GRAV = a.use_gravity; BACKLASH = a.backlash
    os.makedirs(a.outdir, exist_ok=True)
    d = pd.read_csv(a.log); d = d[(d.phase >= 1) & (d.esp_ms > 0)].reset_index(drop=True)
    poses = held_poses(d, a.max_step)
    train, test = split(poses)
    L = []
    L.append(f"Mounting fit from {os.path.basename(a.log)}: {len(poses)} held poses ({len(train)} train, {len(test)} test, test = repeated poses)")
    L.append("Gravity direction from the " + ("BNO055 gravity vector." if a.use_gravity else "BNO055 quaternion tilt (accelerometer-referenced, no magnetometer)."))
    chk = [p[n + "_gq"] for p in poses for n in MOVING if n + "_gq" in p]
    if chk: L.append(f"Check: quaternion tilt vs BNO gravity vector agree to {np.median(chk):.2f} deg median, {np.max(chk):.2f} max.")
    nx = nparams(a.j2_gain)
    x0 = np.zeros(nx)
    if a.j2_gain: x0[11] = 1.0
    sol = least_squares(resid, x0, args=(poses, train, a.j2_gain))
    T, C, gain = unpack(sol.x, a.j2_gain)
    x00 = np.zeros(nx)
    if a.j2_gain: x00[11] = 1.0
    T0, C0, g0 = unpack(x00, a.j2_gain)
    # uncertainty from the Jacobian (residual scale from train fit)
    J = sol.jac; dof = max(1, len(sol.fun) - nx); s2 = np.sum(sol.fun**2) / dof
    try: cov = np.linalg.inv(J.T @ J) * s2; sd = np.degrees(np.sqrt(np.diag(cov)))
    except np.linalg.LinAlgError: sd = np.full(nx, np.nan)
    L.append("")
    L.append(f"Base tilt on the floor: {np.degrees(np.linalg.norm(sol.x[:2])):.2f} deg  (about X {np.degrees(sol.x[0]):+.2f}, Y {np.degrees(sol.x[1]):+.2f})")
    if a.j2_gain: L.append(f"J2 gain (link / encoder): {gain[0]:.4f}")
    if a.backlash:
        k0 = 12 if a.j2_gain else 11
        L.append("Backlash half-width (link = encoder + b * last move direction) [deg]: " +
                 "  ".join(f"J{j+1} {gain[1][j]:+.2f} (+-{np.radians(sd[k0+i]):.2f})" for i, j in enumerate(BL_JOINTS)))
    L.append("")
    L.append("Gravity-direction error per IMU [deg], current mounting -> fitted mounting:")
    L.append(f"{'IMU':6s} {'train now':>10} {'train fit':>10} {'TEST now':>10} {'TEST fit':>10}")
    for n in MOVING:
        r = []
        for idx in (train, test):
            if not idx: r += [np.nan, np.nan]; continue
            p0, m0 = predict(poses, idx, T0, C0, g0)[0][n]
            p1, m1 = predict(poses, idx, T, C, gain)[0][n]
            r += [np.sqrt(np.mean(ang_err(p0, m0)**2)), np.sqrt(np.mean(ang_err(p1, m1)**2))]
        L.append(f"{n:6s} {r[0]:10.2f} {r[1]:10.2f} {r[2]:10.2f} {r[3]:10.2f}")
    L.append("  (rms over poses. 'now' = current kImuMount without a tare: the live code's tare at home hides the")
    L.append("   error at home, but it comes back away from home.)")
    L.append("")
    L.append("Fitted mounting corrections (rotation applied to the current kImuMount, base frame at home):")
    for i, n in enumerate(MOVING):
        c = sol.x[2 + 3*i: 5 + 3*i]; ang = np.degrees(np.linalg.norm(c))
        ax = c / (np.linalg.norm(c) + 1e-12)
        ax_s = rot(conj(M0[n]), ax)[0]                     # same axis in the chip's own frame
        M = mul(C[n], M0[n])[0]; M *= np.sign(M[0]) if M[0] != 0 else 1
        L.append(f"  {n:6s} {ang:5.2f} deg  (+-{np.linalg.norm(sd[2+3*i:5+3*i]):.2f})  about base axis ({ax[0]:+.2f},{ax[1]:+.2f},{ax[2]:+.2f})"
                 f" = chip axis ({ax_s[0]:+.2f},{ax_s[1]:+.2f},{ax_s[2]:+.2f})")
        L.append(f"         components [deg]: about base X {np.degrees(c[0]):+6.2f}  Y {np.degrees(c[1]):+6.2f}  Z(vertical) {np.degrees(c[2]):+6.2f}")
        L.append(f"         new kImuMount = {{{M[0]:.4f}, {M[1]:.4f}, {M[2]:.4f}, {M[3]:.4f}}}   (now {{{', '.join(f'{v:.4f}' for v in M0[n][0])}}})")
    # base IMU: tilt only
    gb = rot(T, DOWN)[0]
    gm = np.mean([p["base"] for p in poses], axis=0); gm /= np.linalg.norm(gm)
    gp = rot(conj(M0["base"]), gb)[0]
    L.append(f"  base   tilt error of current mounting: {np.degrees(np.arccos(np.clip(gp @ gm, -1, 1))):.2f} deg (heading part not observable: base never turns)")
    L.append("")
    L.append("Per pose (test poses marked *): gravity error [deg] now -> fitted, for arm / fore / wrist")
    allidx = list(range(len(poses)))
    r0, _ = predict(poses, allidx, T0, C0, g0); r1, _ = predict(poses, allidx, T, C, gain)
    for k, i in enumerate(allidx):
        p = poses[i]
        L.append(f"  {'*' if i in test else ' '} step {p['step']:3d} enc {' '.join(f'{v:6.1f}' for v in p['enc'][:5])} | " +
                 "  ".join(f"{n} {ang_err(r0[n][0][k:k+1], r0[n][1][k:k+1])[0]:5.2f}->{ang_err(r1[n][0][k:k+1], r1[n][1][k:k+1])[0]:5.2f}" for n in MOVING))
    txt = "\n".join(L)
    open(os.path.join(a.outdir, "mount_fit.txt"), "w").write(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
