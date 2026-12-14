#!/usr/bin/env python3
"""mount_compare.py LOG OUTDIR [--max-step N] : nominal vs measured mountings on the SAME log (raw quaternions).

For each mounting set, does what the live code does (ImuJoints.hpp): tare at the first held home pose
(ref = q * M^-1 * link^-1 * M), aligned al = M * ref^-1 * q * M^-1, IMU joint angles from JointsFromImus.
Scores at every held pose:
  - error rotation of each IMU vs the encoder link rotation, split into x (tilt across), y (tilt along the
    joint axes) and z (heading) in the base frame
  - IMU joint angle - encoder, J1..J5
The 'flip test': the forearm x error at J2/J3 = +-30 should no longer change sign with the joint direction.
"""
import sys, os, argparse
import numpy as np
import pandas as pd
sys.path.insert(0, os.path.dirname(__file__))
from mount_fit import mul, conj, rot, axang, Z, mY, NAMES, held_poses, links

D = 180 / np.pi
NOMINAL = {"arm": [0.0, 1.0, 0.0, 0.0], "wrist": [0.0, 0.0, 0.7071, 0.7071],
           "base": [0.5, 0.5, -0.5, -0.5], "fore": [0.5, 0.5, -0.5, 0.5]}
MEASURED = {"arm": [0.0233, 0.9997, 0.0082, -0.0084], "wrist": [0.0115, 0.0267, -0.7168, -0.6967],
            "base": [0.5, 0.5, -0.5, -0.5], "fore": [0.5193, 0.4853, -0.4868, 0.5078]}
mY_ = np.array([0, -1.0, 0])


def nq(v): v = np.array([v], float); return v / np.linalg.norm(v)


def twist(q, a):
    qa = q[:, 1]*a[0] + q[:, 2]*a[1] + q[:, 3]*a[2]
    return np.degrees(np.arctan2(2*q[:, 0]*qa, q[:, 0]**2 - qa**2))


def two_angles(q, a1, a2):
    b = rot(q, np.tile(a2, (len(q), 1)))
    c = np.cross(np.tile(a2, (len(q), 1)), b)
    t1 = np.degrees(np.arctan2(c @ a1, b @ a2))
    t2 = twist(mul(conj(axang(a1, t1)), q), a2)
    return t1, t2


def joints(al):
    j1, j2 = two_angles(mul(conj(al["base"]), al["arm"]), Z, mY_)
    j3 = twist(mul(conj(al["arm"]), al["fore"]), mY_)
    j4, j5 = two_angles(mul(conj(al["fore"]), al["wrist"]), mY_, Z)
    return np.column_stack([j1, j2, j3, j4, j5])


def rotvec(E):
    E = E * np.sign(E[:, :1] + 1e-12)
    ang = 2*np.arccos(np.clip(E[:, 0], -1, 1)); s = np.sqrt(np.maximum(1 - E[:, 0]**2, 1e-12))
    return E[:, 1:] / s[:, None] * ang[:, None] * D


def evaluate(poses, mounts):
    E = np.array([p["enc"] for p in poses])
    L = links(E)
    M = {n: nq(mounts[n]) for n in NAMES}
    raw = {n: np.array([p[n + "_q"][-1] for p in poses]) for n in NAMES}   # last sample of each hold
    raw = {n: np.array([p[n + "_q"].mean(0) / np.linalg.norm(p[n + "_q"].mean(0)) for p in poses]) for n in NAMES}
    h = next(i for i, p in enumerate(poses) if np.all(np.abs(p["enc"][:5]) < 2))   # tare pose
    al, err = {}, {}
    for n in NAMES:
        ref = mul(mul(mul(raw[n][h:h+1], conj(M[n])), conj(L[n][h:h+1])), M[n])
        al[n] = mul(mul(M[n], mul(conj(ref), raw[n])), conj(M[n]))
        err[n] = rotvec(mul(al[n], conj(L[n])))
    jerr = joints(al) - E[:, :5]
    jerr = (jerr + 180) % 360 - 180
    return err, jerr


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("log"); ap.add_argument("outdir")
    ap.add_argument("--max-step", type=int, default=10**9)
    a = ap.parse_args(); os.makedirs(a.outdir, exist_ok=True)
    d = pd.read_csv(a.log); d = d[(d.phase >= 1) & (d.esp_ms > 0)].reset_index(drop=True)
    poses = held_poses(d, a.max_step)
    R = {k: evaluate(poses, m) for k, m in (("nominal", NOMINAL), ("measured", MEASURED))}
    L = [f"{os.path.basename(a.log)}: {len(poses)} held poses, same raw data, tare at the first home pose like the live code.", ""]
    L.append("rms over held poses [deg]          x (tilt across)    y (along joint axes)    z (heading)     total")
    for n in ["arm", "fore", "wrist"]:
        for k in R:
            e = R[k][0][n]; r = np.sqrt(np.mean(e**2, axis=0))
            L.append(f"  {n:5s} {k:9s}               {r[0]:7.2f}            {r[1]:7.2f}             {r[2]:7.2f}      {np.sqrt(np.mean(np.sum(e**2,1))):7.2f}")
    L.append("")
    L.append("IMU joint angle - encoder, rms over held poses [deg]   J1     J2     J3     J4     J5")
    for k in R:
        j = R[k][1]; L.append(f"  {k:9s}                                       " + " ".join(f"{v:6.2f}" for v in np.sqrt(np.mean(j**2, 0))))
    L.append("  (max |.|)")
    for k in R:
        j = R[k][1]; L.append(f"  {k:9s}                                       " + " ".join(f"{v:6.2f}" for v in np.max(np.abs(j), 0)))
    L.append("")
    L.append("Flip test: forearm / wrist error components at single-joint +-30 poses [deg] (x, y, z)")
    for jj in range(5):
        for sgn in (30, -30):
            idx = [i for i, p in enumerate(poses) if abs(p["enc"][jj] - sgn) < 3 and np.all(np.abs(np.delete(p["enc"][:5], jj)) < 3)]
            if not idx: continue
            s = f"  J{jj+1} {sgn:+d} ({len(idx)})"
            for k in R:
                f = R[k][0]["fore"][idx].mean(0); w = R[k][0]["wrist"][idx].mean(0)
                s += f" | {k[:4]} fore {f[0]:+5.2f} {f[1]:+5.2f} {f[2]:+5.2f}  wrist {w[0]:+5.2f} {w[1]:+5.2f} {w[2]:+5.2f}"
            L.append(s)
    txt = "\n".join(L); print(txt)
    open(os.path.join(a.outdir, "mount_compare.txt"), "w").write(txt + "\n")


if __name__ == "__main__":
    main()
