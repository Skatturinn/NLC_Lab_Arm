#!/usr/bin/env python3
"""causal_sweep.py - IMU share 0..100 % with the REAL C++ filter (proposal_headers/ArmKF.hpp via build/replay_v2).

The filter is causal: each reading is used when the Jetson has it, with its age (encoder 0, IMU packet
now - (ESP32 time + offset - lag)). Charts: speed and angle for each share, metrics to pick the share,
and (for a home test log) the error at home after the moves.

Usage: causal_sweep.py LOG.csv OUTDIR [q_acc] [lag_ms]
"""
import os, sys, subprocess, tempfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(__file__))
import csv

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.environ.get("REPLAY_BIN", os.path.join(HERE, "..", "build", "replay_v2"))
SHARES = [round(0.1 * i, 1) for i in range(11)]


def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r["phase"] in ("1", "2", "3", "99") and float(r["esp_ms"]) > 0]
    t = np.array([float(r["t"]) for r in rows])
    e = np.array([[float(r[f"enc{j}"]) for j in range(1, 6)] for r in rows])
    m = np.array([[float(r[f"imu{j}"]) for j in range(1, 6)] for r in rows])
    ph = np.array([int(r["phase"]) for r in rows])
    ch = np.any(np.diff(e, axis=0) != 0, axis=1)
    off = int(np.argmax([ch[o::5].sum() for o in range(5)])) + 1
    ei = np.arange(off, len(t), 5)
    et, ez = t[ei], e[ei]
    ve = np.zeros_like(ez); ve[1:-1] = (ez[2:] - ez[:-2]) / (et[2:, None] - et[:-2, None])
    Re = np.column_stack([np.interp(t, et, ve[:, j]) for j in range(5)])
    Ei = np.column_stack([np.interp(t, et, ez[:, j]) for j in range(5)])   # encoder angle between readings
    mov = np.zeros(len(t), bool); mov[10:] = np.any(np.abs(e[10:] - e[:-10]) > 0.3, axis=1)
    return dict(t=t, e=e, m=m, ph=ph, Re=Re, Ei=Ei, mov=mov)


def replay(log, share, qa, lag, gap=(-1, -1)):
    out = tempfile.NamedTemporaryFile(suffix=".csv", delete=False).name
    subprocess.run([BIN, log, out, str(share), str(qa), str(lag), str(gap[0]), str(gap[1])], check=True)
    C = np.genfromtxt(out, delimiter=",", names=True); os.unlink(out)
    g = lambda p: np.column_stack([C[f"{p}{j}"] for j in range(1, 6)])
    return dict(th=g("kf"), om=g("vel"), ie=g("ie"), ii=g("ii"))


def rms(x):
    x = np.asarray(x, float); x = x[~np.isnan(x)]
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float("nan")


def main():
    log, outdir = sys.argv[1], sys.argv[2]; os.makedirs(outdir, exist_ok=True)
    qa = float(sys.argv[3]) if len(sys.argv) > 3 else 3e5
    lag = float(sys.argv[4]) if len(sys.argv) > 4 else 30.0
    D = load(log); t = D["t"]; mov = D["mov"]; Re = D["Re"]; e = D["e"]
    t_rel = t - t[0]
    # 1 s encoder outage covering the end of the longest move
    runs, i = [], 0
    while i < len(t):
        if mov[i]:
            s = i
            while i < len(t) and mov[i]: i += 1
            runs.append((s, i))
        i += 1
    s, f = max(runs, key=lambda r: r[1] - r[0]); gap = (t[f] - 0.6, t[f] + 0.4)
    gw = (t >= gap[0]) & (t < gap[1] + 0.5)
    home = D["ph"] == 2
    lines = [f"Causal C++ filter (proposal ArmKF) on {os.path.basename(log)}: q_acc {qa:.0e}, IMU lag {lag:.0f} ms",
             "J1..J5 rms while moving unless noted",
             " IMU%  pred-next-enc  pred-next-IMU  speed-err  angle-err  still-speed  outage-worst" + ("   home: filter-enc  IMU-enc (mean |.| over J1..J5, last 5 s)" if home.any() else ""),
             "        deg            deg            deg/s      deg        deg/s        deg"]
    res = {}
    for w in SHARES:
        r = replay(log, w, qa, lag); g = replay(log, w, qa, lag, gap)
        st = ~mov; st[:50] = False
        row = dict(pe=rms(r["ie"][mov]), pi=rms(r["ii"][mov]), se=rms((r["om"] - Re)[mov]), ae=rms((r["th"] - D["Ei"])[mov]),
                   st=rms(r["om"][st]), out=float(np.max(np.abs(g["th"] - D["Ei"])[gw])), th=r["th"], om=r["om"])
        txt = f"  {int(w*100):3d}   {row['pe']:8.3f}       {row['pi']:8.3f}       {row['se']:6.2f}    {row['ae']:6.3f}     {row['st']:6.2f}      {row['out']:6.2f}"
        if home.any():
            last = home & (t > t[home][-1] - 5)
            row["home_f"] = np.abs(r["th"][last] - e[last]).mean(axis=0)
            row["home_i"] = np.abs(D["m"][last] - e[last]).mean(axis=0)
            txt += f"        {row['home_f'].mean():6.3f}      {row['home_i'].mean():6.3f}"
        res[w] = row; lines.append(txt); print(txt, flush=True)
    open(os.path.join(outdir, "causal_sweep.txt"), "w").write("\n".join(lines) + "\n")

    x = [int(w * 100) for w in SHARES]
    # ---- metrics chart
    fig, ax = plt.subplots(2, 3, figsize=(18, 9))
    ax[0, 0].plot(x, [res[w]["pe"] for w in SHARES], "o-", color="#7570b3", label="next encoder reading")
    ax[0, 0].plot(x, [res[w]["pi"] for w in SHARES], "o-", color="#e7298a", label="next IMU packet")
    ax[0, 0].plot(x, [res[w]["pe"] + res[w]["pi"] for w in SHARES], "o--", color="k", label="sum")
    ax[0, 0].set_title("Predicting the next reading before seeing it [deg]")
    ax[0, 1].plot(x, [res[w]["se"] for w in SHARES], "o-", color="#1b9e77"); ax[0, 1].set_title("Speed error while moving vs encoder reference [deg/s]")
    ax[0, 2].plot(x, [res[w]["ae"] for w in SHARES], "o-", color="#1b9e77"); ax[0, 2].set_title("Angle error while moving vs encoder [deg]")
    ax[1, 0].plot(x, [res[w]["st"] for w in SHARES], "o-", color="#666"); ax[1, 0].set_title("Speed while still (should be 0) [deg/s]")
    ax[1, 1].plot(x, [res[w]["out"] for w in SHARES], "o-", color="#d95f02"); ax[1, 1].set_yscale("log")
    ax[1, 1].set_title("Worst angle error, 1 s with no encoder readings [deg]")
    if home.any():
        ax[1, 2].plot(x, [res[w]["home_f"].mean() for w in SHARES], "o-", color="#1b9e77", label="filter vs encoder")
        ax[1, 2].axhline(res[0.0]["home_i"].mean(), color="#e7298a", ls="--", label="raw IMU vs encoder")
        ax[1, 2].set_title("Back at home (0,0,0,0,0): mean |error| over J1..J5 [deg]")
    else:
        ax[1, 2].axis("off")
    for a in ax.flat:
        if a.axison:
            a.set_xticks(x); a.grid(alpha=.3); a.set_xlabel("IMU share [%]  (0 = encoders only, 100 = IMU only)")
            if a.get_legend_handles_labels()[0]: a.legend(fontsize=9)
    fig.suptitle(f"Picking the IMU share - real-time C++ filter, no guess ({os.path.basename(log)})", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(outdir, "15_causal_metrics.png"), dpi=95); plt.close(fig)

    # ---- speed and angle grids, one per joint with the most motion
    for j in range(5):
        W = min(len(t), 1000); busy = np.convolve(mov.astype(float), np.ones(W), "valid"); s0 = int(np.argmax(busy)); win = slice(s0, s0 + W)
        for kind in ("speed", "angle"):
            fig, ax = plt.subplots(4, 3, figsize=(17, 14), sharex=True, sharey=False)
            for k, w in enumerate(SHARES):
                a = ax.flat[k]
                if kind == "speed":
                    a.plot(t_rel[win], Re[win, j], color="k", lw=2.4, alpha=.25, label="encoder reference")
                    a.plot(t_rel[win], res[w]["om"][win, j], color="#1b9e77", lw=1.1, label="filter speed")
                else:   # angles all overlap at full scale, so show the difference from the encoder
                    a.axhline(0, color="k", lw=2.4, alpha=.25, label="encoder (0)")
                    a.plot(t_rel[win], D["m"][win, j] - D["Ei"][win, j], color="#e7298a", lw=0.9, alpha=.7, label="raw IMU - encoder")
                    a.plot(t_rel[win], res[w]["th"][win, j] - D["Ei"][win, j], color="#1b9e77", lw=1.1, label="filter - encoder")
                a.set_title(f"IMU {int(w*100)}% / encoder {100-int(w*100)}%", fontsize=10); a.grid(alpha=.3)
                if k % 3 == 0: a.set_ylabel(f"J{j+1} speed [deg/s]" if kind == "speed" else f"J{j+1} angle - encoder [deg]")
            ax.flat[0].legend(fontsize=8)
            # 12th panel: the angle itself (angle charts) / error for a few shares (speed charts)
            a = ax.flat[11]
            if kind == "angle":
                a.plot(t_rel[win], e[win, j], color="k", lw=2.4, alpha=.25, label="encoder")
                a.plot(t_rel[win], res[0.3]["th"][win, j], color="#1b9e77", lw=1.1, label="filter 30% IMU")
                a.set_title("the angle itself", fontsize=10); a.grid(alpha=.3); a.legend(fontsize=8)
                a.set_ylim(e[win, j].min() - 3, e[win, j].max() + 3)
                for a2 in ax[-1]: a2.set_xlabel("time [s]")
                lim = 1.2 * max(1.0, np.percentile(np.abs(D["m"][win, j] - D["Ei"][win, j]), 99.5))
                for a2 in ax.flat[:11]: a2.set_ylim(-lim, lim)
                fig.suptitle(f"J{j+1} angle error vs encoder for each IMU share (real-time filter, no guess)", fontsize=13)
                fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(outdir, f"16_{kind}_J{j+1}.png"), dpi=85); plt.close(fig)
                continue
            for w, c in ((0.0, "#7570b3"), (0.5, "#1b9e77"), (1.0, "#e7298a")):
                ref = Re[win, j] if kind == "speed" else D["Ei"][win, j]
                val = res[w]["om"][win, j] if kind == "speed" else res[w]["th"][win, j]
                a.plot(t_rel[win], val - ref, color=c, lw=0.9, label=f"{int(w*100)}% IMU")
            a.set_title(f"{kind} error vs encoder", fontsize=10); a.grid(alpha=.3); a.legend(fontsize=8)
            if kind == "speed":
                lim = 1.25 * max(5, np.abs(Re[win, j]).max())
                for a2 in ax.flat[:11]: a2.set_ylim(-lim, lim)
            for a in ax[-1]: a.set_xlabel("time [s]")
            fig.suptitle(f"J{j+1} {kind} for each IMU share (real-time filter, no guess)", fontsize=13)
            fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(outdir, f"16_{kind}_J{j+1}.png"), dpi=85); plt.close(fig)


if __name__ == "__main__":
    main()
