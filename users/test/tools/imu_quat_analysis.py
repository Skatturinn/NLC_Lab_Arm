#!/usr/bin/env python3
"""imu_quat_analysis.py LOG OUTDIR : where does each IMU's error come from? (log from imu_quat_sweep)

For each IMU k, the encoders give the link rotation it should see (ImuJoints.hpp LinkArm/LinkForearm/LinkWrist,
base = identity). Error rotation in the base frame:  E_k = al_k * link_k^-1  (identity if the IMU is perfect).
E_k is split into
  heading : twist of E_k about the vertical (world Z)       -> magnetometer / gyro heading error
  tilt    : the rest (angle between true and IMU 'up')     -> gravity-corrected part, should be small
Mounting-error test: a wrong mounting M gives E = (link * c * link^-1) type errors whose size grows with the
joint angle moved; a heading error is about Z whatever moved. We print the heading/tilt error per IMU at each
held pose (2 s holds), and the IMU-vs-encoder relative heading of forearm/wrist (the J5 problem).
Hamilton product, w,x,y,z, as in ImuJoints.hpp.
"""
import sys, os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

R2D = 180 / np.pi


def mul(a, b):
    w1, x1, y1, z1 = a.T; w2, x2, y2, z2 = b.T
    return np.stack([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2], axis=1)


def conj(q): return q * np.array([1, -1, -1, -1])


def axang(axis, deg):
    h = np.radians(deg) / 2
    return np.column_stack([np.cos(h), axis[0]*np.sin(h), axis[1]*np.sin(h), axis[2]*np.sin(h)])


def twist_deg(q, a):
    qa = q[:, 1]*a[0] + q[:, 2]*a[1] + q[:, 3]*a[2]
    return np.degrees(np.arctan2(2*q[:, 0]*qa, q[:, 0]**2 - qa**2))


def rotate(q, v):
    p = np.column_stack([np.zeros(len(q)), np.tile(v, (len(q), 1))])
    return mul(mul(q, p), conj(q))[:, 1:]


def angle_deg(q):
    return np.degrees(2*np.arccos(np.clip(np.abs(q[:, 0]), 0, 1)))


Z = np.array([0, 0, 1.0]); mY = np.array([0, -1.0, 0])

log, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
d = pd.read_csv(log)
d = d[(d.phase >= 1) & (d.esp_ms > 0)].reset_index(drop=True)
t = d.t_ms.values / 1000; t -= t[0]
e = np.column_stack([d[f"enc{j}"].values for j in range(1, 7)])
arm = mul(axang(Z, e[:, 0]), axang(mY, e[:, 1]))
fore = mul(arm, axang(mY, e[:, 2]))
wrist = mul(mul(fore, axang(mY, e[:, 3])), axang(Z, e[:, 4]))
link = {"base": np.tile([1.0, 0, 0, 0], (len(d), 1)), "arm": arm, "fore": fore, "wrist": wrist}
al = {n: np.column_stack([d[f"al_{n}_{c}"].values for c in "wxyz"]) for n in link}

res = {}
for n in link:
    E = mul(al[n], conj(link[n]))
    E *= np.sign(E[:, :1] + 1e-12)
    head = twist_deg(E, Z)
    up = rotate(E, Z)                                # where E sends 'up'
    tilt = np.degrees(np.arccos(np.clip(up[:, 2], -1, 1)))
    # tilt direction: rotation about world X (roll) and Y (pitch) parts
    res[n] = dict(E=E, head=head, tilt=tilt, tot=angle_deg(E), tx=np.degrees(np.arctan2(-up[:, 1], up[:, 2])),
                  ty=np.degrees(np.arctan2(up[:, 0], up[:, 2])))

# relative heading of wrist vs forearm and arm vs base (what J5 and J1 see)
def rel_err(a, b):
    meas = mul(conj(al[a]), al[b]); true = mul(conj(link[a]), link[b])
    E = mul(meas, conj(true)); E *= np.sign(E[:, :1] + 1e-12)
    return angle_deg(E)

# held poses: encoders unchanged for the last 1.5 s of each step
step = d.step.values
lines = ["Error of each IMU's aligned orientation vs the encoder link rotation, at each held pose (last 1 s of the 2 s hold).",
         "heading = error about vertical [deg], tilt = error of the 'up' direction [deg]. enc = J1..J5.", ""]
hdr = f"{'step':>4} {'ph':>2} {'enc J1..J5':>30} | " + " | ".join(f"{n:>5} head  tilt" for n in link) + " | J5 rel err  J1 rel err"
lines.append(hdr)
rows = []
for s in np.unique(step):
    idx = np.where(step == s)[0]
    if len(idx) < 150: continue
    tt = t[idx]; sel = idx[tt >= tt[-1] - 1.0]
    r = dict(step=s, ph=d.phase.values[sel[0]], enc=np.median(e[sel, :5], axis=0))
    for n in link:
        r[n + "_h"] = np.median(res[n]["head"][sel]); r[n + "_t"] = np.median(res[n]["tilt"][sel])
    r["j5"] = np.median(rel_err("fore", "wrist")[sel]); r["j1"] = np.median(rel_err("base", "arm")[sel])
    rows.append(r)
    lines.append(f"{s:4d} {r['ph']:2d} {' '.join(f'{v:5.1f}' for v in r['enc']):>30} | " +
                 " | ".join(f"{r[n+'_h']:+6.2f} {r[n+'_t']:5.2f}" for n in link) + f" | {r['j5']:8.2f}  {r['j1']:8.2f}")
R = pd.DataFrame(rows)
lines.append("")
lines.append("Summary over held poses: rms heading error / rms tilt error per IMU [deg]")
for n in link:
    lines.append(f"  {n:5s}  heading {np.sqrt(np.mean(R[n+'_h']**2)):6.2f}   tilt {np.sqrt(np.mean(R[n+'_t']**2)):6.2f}   "
                 f"max |heading| {np.max(np.abs(R[n+'_h'])):6.2f}   max tilt {np.max(R[n+'_t']):6.2f}")
# mounting test: heading error vs joint angle at the single-joint poses (phase 1)
lines.append("")
lines.append("Mounting test (phase 1, one joint at +-30): error that flips sign with the joint direction = mounting/scale;")
lines.append("error that is the same at +30 and -30 or grows with time = heading drift.")
p1 = R[R.ph == 1]
for j in range(5):
    for sgn in (+30, -30):
        m = p1[np.isclose(p1.enc.apply(lambda v: v[j]), sgn, atol=3) & p1.enc.apply(lambda v: np.all(np.abs(np.delete(v, j)) < 3))]
        if len(m):
            lines.append(f"  J{j+1} at {sgn:+d}: " + "  ".join(f"{n} h{m[n+'_h'].mean():+6.2f} t{m[n+'_t'].mean():5.2f}" for n in link)
                         + f"   J5rel {m.j5.mean():5.2f}  J1rel {m.j1.mean():5.2f}")
cal = d[[c for c in d.columns if c.startswith("cal_")]].iloc[-1]
lines.append("")
lines.append("Calibration at end (sys/gyro/acc/mag): " + ", ".join(f"{c[4:]}={int(v)>>6}/{(int(v)>>4)&3}/{(int(v)>>2)&3}/{int(v)&3}" for c, v in cal.items()))
txt = "\n".join(lines)
open(os.path.join(out, "imu_quat_analysis.txt"), "w").write(txt + "\n")
print(txt)

vm = step <= int(os.environ.get("VALID_MAX_STEP", "45"))   # after this the ESP32 lost all IMUs (2026-12-13 run)
fig, ax = plt.subplots(3, 1, figsize=(15, 10), sharex=True)
cols = {"base": "#7b52b8", "arm": "#2a6fdb", "fore": "#3a9a4a", "wrist": "#c23b3b"}
for n in link:
    ax[0].plot(t[vm], res[n]["head"][vm], color=cols[n], lw=0.8, label=n)
    ax[1].plot(t[vm], res[n]["tilt"][vm], color=cols[n], lw=0.8, label=n)
ax[0].set_ylabel("heading error [deg]"); ax[1].set_ylabel("tilt error [deg]")
ax[0].set_title("Each IMU vs the orientation the encoders say it should have")
for j in range(5): ax[2].plot(t[vm], e[vm, j], lw=0.8, label=f"J{j+1}")
ax[2].set_ylabel("encoder [deg]"); ax[2].set_xlabel("time [s]")
for a in ax: a.grid(alpha=0.3); a.legend(ncol=5, fontsize=8, loc="upper left")
fig.tight_layout(); fig.savefig(os.path.join(out, "27_imu_heading_vs_tilt.png"), dpi=110)

# ---- signed error axes (rotation vector of E in the base frame), valid steps only ----
VALID_MAX_STEP = int(os.environ.get("VALID_MAX_STEP", "45"))
def rotvec(E):
    ang = 2*np.arccos(np.clip(E[:, 0], -1, 1)); s = np.sqrt(np.maximum(1 - E[:, 0]**2, 1e-12))
    return E[:, 1:] / s[:, None] * ang[:, None] * R2D
lines2 = ["", f"Signed error rotation (base frame) at held poses, steps <= {VALID_MAX_STEP} [deg]:",
          "  x: about base X (horizontal, across J2's axis)  y: about base Y (= -J2/J3/J4 axis: link angle too big/small)  z: heading",
          f"{'step':>4} {'enc J1..J5':>30} | " + " | ".join(f"{n:>5}   x      y      z  " for n in link)]
RV = {n: rotvec(res[n]["E"]) for n in link}
sumrows = []
for s in np.unique(step):
    if s > VALID_MAX_STEP: continue
    idx = np.where(step == s)[0]
    if len(idx) < 150: continue
    tt = t[idx]; sel = idx[tt >= tt[-1] - 1.0]
    v = {n: np.median(RV[n][sel], axis=0) for n in link}
    sumrows.append(dict(step=s, enc=np.median(e[sel, :5], axis=0), **{n: v[n] for n in link}))
    lines2.append(f"{s:4d} {' '.join(f'{x:5.1f}' for x in np.median(e[sel, :5], axis=0)):>30} | " +
                  " | ".join(f"{v[n][0]:+6.2f} {v[n][1]:+6.2f} {v[n][2]:+6.2f}" for n in link))
lines2.append("")
lines2.append("rms over valid held poses [deg]:   x (tilt across)   y (tilt along joint axes)   z (heading)")
for n in link:
    A = np.array([r[n] for r in sumrows]); r = np.sqrt(np.mean(A**2, axis=0))
    lines2.append(f"  {n:5s}  {r[0]:8.2f}  {r[1]:8.2f}  {r[2]:8.2f}")
txt2 = "\n".join(lines2)
open(os.path.join(out, "imu_quat_analysis.txt"), "a").write(txt2 + "\n")
print(txt2)
