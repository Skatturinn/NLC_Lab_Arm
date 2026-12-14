#!/usr/bin/env python3
"""raw_mount_fit.py LOG : chip mountings from the RAW gyro (no accelerometer, no fusion).

During joint moves the chip measures  w_chip = (1+s) * M^T * L(th)^T * w_base(th, th_dot)  (+ bias).
With u = L^T w_base from the encoders and m = w_chip - bias, the mounting M is the rotation that best maps
m onto u (Wahba / Kabsch, SVD). Each chip sees at least two non-parallel joint axes (J1 vertical, J2 horizontal),
so M is fully determined. Encoder rates are taken GYRO_LEAD s later (the raw gyro leads the encoder readings).
Also prints the gyro scale (|u| vs |m|) and the accelerometer bias left after the new mounting (still poses).
"""
import sys, os
import numpy as np
import pandas as pd
sys.path.insert(0, os.path.dirname(__file__))
from raw_ekf import rz, rmy, qmat, Zb, mY, CHIPS
from mount_compare import MEASURED

GYRO_LEAD = 0.020
log = sys.argv[1]
d = pd.read_csv(log)
d = d[(d.phase >= 1) & (d.esp_ms > 0)].drop_duplicates("esp_ms").reset_index(drop=True)
ti = d.imu_t_ms.values / 1000
dd = pd.read_csv(log); dd = dd[(dd.phase >= 1) & (dd.esp_ms > 0)].drop_duplicates("enc_t_ms")
te = dd.enc_t_ms.values / 1000
Eenc = np.column_stack([dd[f"enc{j}"].values for j in range(1, 6)])
th = np.column_stack([np.interp(ti + GYRO_LEAD, te, Eenc[:, j]) for j in range(5)])
thd = np.column_stack([np.interp(ti + GYRO_LEAD, te, np.gradient(Eenc[:, j], te)) for j in range(5)])
still = np.all(np.abs(thd) < 0.2, axis=1)
NJ = {"arm": 2, "fore": 3, "wrist": 5}


def link_and_axes(t):
    R1 = rz(t[0]); Ra = R1 @ rmy(t[1]); Rf = Ra @ rmy(t[2]); R4 = Rf @ rmy(t[3]); Rw = R4 @ rz(t[4])
    return {"arm": Ra, "fore": Rf, "wrist": Rw}, [Zb, R1 @ mY, Ra @ mY, Rf @ mY, R4 @ Zb]


def angle(Ra, Rb):
    return np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


out = {}
for c in CHIPS:
    g = np.column_stack([d[f"gyro_{c}_{a}"].values for a in "xyz"])
    bias = g[still].mean(0)
    U, Mm = [], []
    for i in np.where(np.linalg.norm(thd[:, :NJ[c]], axis=1) > 8)[0]:
        L, ax = link_and_axes(th[i])
        wb = sum(ax[j] * thd[i, j] for j in range(NJ[c]))
        U.append(L[c].T @ wb); Mm.append(g[i] - bias)
    U, Mm = np.array(U), np.array(Mm)
    H = Mm.T @ U                                   # find M with U ~ M Mm  ->  maximize tr(M^T sum u m^T)
    u_, s_, vt = np.linalg.svd(U.T @ Mm)
    D = np.diag([1, 1, np.sign(np.linalg.det(u_ @ vt))])
    Mfit = u_ @ D @ vt
    scale = np.sum(Mm * (U @ Mfit)) / np.sum(U * U) if False else np.sum((Mfit @ Mm.T).T * U) / np.sum(U * U)
    res = np.degrees(np.arccos(np.clip(np.sum((Mfit @ Mm.T).T * U, 1) / np.linalg.norm(Mm, axis=1) / np.linalg.norm(U, axis=1), -1, 1)))
    Mold = qmat(MEASURED[c])
    resold = np.degrees(np.arccos(np.clip(np.sum((Mold @ Mm.T).T * U, 1) / np.linalg.norm(Mm, axis=1) / np.linalg.norm(U, axis=1), -1, 1)))
    # accelerometer with the new mounting, at still samples: bias = a - g * R^T up
    a = np.column_stack([d[f"acc_{c}_{x}"].values for x in "xyz"])
    rb = []
    for i in np.where(still)[0][::5]:
        L, _ = link_and_axes(th[i])
        rb.append(a[i] - 9.81 * (Mfit.T @ L[c].T @ Zb))
    rb = np.array(rb)
    w = np.sqrt(np.clip(np.trace(Mfit) + 1, 0, None)) / 2
    q = np.array([w, (Mfit[2, 1] - Mfit[1, 2]) / (4 * w), (Mfit[0, 2] - Mfit[2, 0]) / (4 * w), (Mfit[1, 0] - Mfit[0, 1]) / (4 * w)])
    out[c] = dict(q=q, ba=rb.mean(0), sg=scale - 1)
    print(f"{c:5s} samples {len(U):5d}  mounting from gyro vs kImuMount: {angle(Mfit, Mold):5.2f} deg   "
          f"axis residual median {np.median(res):.2f} deg (old {np.median(resold):.2f})   gyro gain {1/scale if scale else 0:.3f}")
    print(f"       quat {np.round(q, 4)}   accel bias with it [m/s^2] mean {np.round(rb.mean(0), 2)}  spread over poses {np.round(rb.std(0), 2)}")
np.save(os.path.join(os.path.dirname(log), "raw_mounts.npy"), out, allow_pickle=True)
