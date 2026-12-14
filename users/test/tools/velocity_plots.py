#!/usr/bin/env python3
"""velocity_plots.py - what joint speeds can we get from our data?

For each joint J1..J5 of one logged live run, three speeds:
  encoder only : (new encoder reading - previous reading) / time between them   (~20 Hz)
  IMU only     : (new IMU joint angle - previous one) / time between them       (~50 Hz)
  hybrid       : the constant-velocity Kalman filter using both (model C in speed_test.py)

Usage: velocity_plots.py LOG.csv OUTDIR
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(__file__))
from speed_test import load, moves, kf_joint, reference_speed

Q_A = 1e5   # chosen on log 1 in speed_test.py


def diff_speed(t, z, new):
    """Speed between consecutive new readings, held until the next one (step plot)."""
    idx = np.where(new)[0]
    v = np.full(len(t), np.nan)
    for a, b in zip(idx[:-1], idx[1:]):
        v[b:] = (z[b] - z[a]) / (t[b] - t[a])
    return v


def main():
    log, outdir = sys.argv[1], sys.argv[2]
    os.makedirs(outdir, exist_ok=True)
    t, e, m, en, inn = load(log)
    import csv
    rows = [r for r in csv.DictReader(open(log)) if r.get("phase", "1") in ("1", "2", "3", "99")]
    has_esp = "esp_ms" in rows[0]
    if has_esp:                                   # keep only rows after the tare (IMU angles valid)
        esp = np.array([float(r["esp_ms"]) for r in rows]) / 1000.0
        keep = esp > 0
        t, e, m, en, inn, esp = t[keep], e[keep], m[keep], en[keep], inn[keep], esp[keep]
        inn = np.r_[True, np.diff(esp) != 0]      # a new packet = a new ESP32 time stamp
    t = t - t[0]
    mov, segs = moves(t, e)
    V_enc = np.column_stack([diff_speed(t, e[:, j], en) for j in range(5)])
    V_imu = np.column_stack([diff_speed(t, m[:, j], inn) for j in range(5)])
    if has_esp:   # same differences, divided by the ESP32 time between packets instead of the Jetson arrival time
        idx = np.where(inn)[0]
        V_esp = np.full_like(V_imu, np.nan)
        for a, b in zip(idx[:-1], idx[1:]):
            V_esp[b:] = (m[b] - m[a]) / (esp[b] - esp[a])
    V_hyb = np.column_stack([kf_joint(t, e[:, j], m[:, j], en, inn, "C", Q_A)[1] for j in range(5)])
    ref = reference_speed(t, e, en)
    name = os.path.splitext(os.path.basename(log))[0]

    C_ENC, C_IMU, C_HYB = "#7570b3", "#d95f02", "#1b9e77"

    def panel_set(fname, w, title):
        srcs = [(V_enc, C_ENC, "encoder only"), (V_imu, C_IMU, "IMU only (Jetson arrival time)")]
        if has_esp: srcs.append((V_esp, "#e7298a", "IMU only (ESP32 time)"))
        srcs.append((V_hyb, C_HYB, "hybrid (Kalman, both)"))
        fig, ax = plt.subplots(5, len(srcs), figsize=(5.3 * len(srcs), 13), sharex=True)
        for j in range(5):
            lim = 1.3 * max(5.0, np.nanpercentile(np.abs(ref[w, j]), 99.5))
            for c, (V, col, lab) in enumerate(srcs):
                a = ax[j, c]
                a.plot(t[w], ref[w, j], color="k", lw=2.5, alpha=.25, label="reference (encoder, centred, after the fact)")
                a.plot(t[w], V[w, j], color=col, lw=1.0, drawstyle="default" if lab.startswith("hybrid") else "steps-post", label=lab)
                clipped = np.nansum(np.abs(V[w, j]) > lim)
                a.set_ylim(-lim, lim); a.grid(alpha=.3)
                if clipped:
                    a.text(0.99, 0.03, f"{clipped} points off-scale", transform=a.transAxes, ha="right", fontsize=7, color=col)
                if j == 0:
                    a.set_title(lab, fontsize=12, color=col)
                if c == 0:
                    a.set_ylabel(f"J{j + 1}  [deg/s]")
                if j == 4:
                    a.set_xlabel("time [s]")
        ax[0, 0].legend(fontsize=7, loc="upper left")
        fig.suptitle(title, fontsize=13)
        fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(outdir, fname), dpi=100); plt.close(fig)

    # 1) a busy 8 s stretch of moves
    W = 800
    busy = np.convolve(mov.astype(float), np.ones(W), "valid")
    s = int(np.argmax(busy))
    panel_set("8_velocity_moving.png", slice(s, s + W),
              f"Joint speed from each source while moving ({name}, speed 10)")

    # 2) arm still: noise floor and anything the encoders cannot see (shake)
    still = ~mov
    run = np.convolve(still.astype(float), np.ones(300), "valid")
    cand = np.where(run == 300)[0]
    s2 = int(cand[len(cand) // 2]) if len(cand) else 0
    panel_set("9_velocity_still.png", slice(s2, s2 + 300),
              f"Joint speed from each source with the arm still ({name}): ideal is 0")

    # 3) summary numbers
    lines = [f"{name}: rms speed [deg/s]",
             "                     moving (error vs reference)        still (should be 0)",
             "                     J1    J2    J3    J4    J5          J1    J2    J3    J4    J5"]
    stl = still.copy(); stl[:50] = False
    rowsrc = [("encoder only", V_enc), ("IMU, Jetson time", V_imu)] + ([("IMU, ESP32 time", V_esp)] if has_esp else []) + [("hybrid", V_hyb)]
    for lab, V in rowsrc:
        mv = [np.sqrt(np.nanmean((V[mov, j] - ref[mov, j]) ** 2)) for j in range(5)]
        st = [np.sqrt(np.nanmean(V[stl, j] ** 2)) for j in range(5)]
        lines.append(f"  {lab:18s} " + " ".join(f"{x:5.1f}" for x in mv) + "       " + " ".join(f"{x:5.1f}" for x in st))
    lines.append(f"  peak reference speed per joint: " + " ".join(f"{np.abs(ref[:, j]).max():5.1f}" for j in range(5)))
    open(os.path.join(outdir, f"velocity_summary_{name}.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
