# kf_report.py : metrics + graphs for the proposed filter. Reads logs/replay/*.csv and logs/live_kf_20261210.csv.
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt, os, sys
D = "logs/replay"; OUT = "plots"; os.makedirs(OUT, exist_ok=True)
def load(p):
    with open(p) as f: h = f.readline().strip().split(",")
    a = np.loadtxt(p, delimiter=",", skiprows=1); return {k: a[:, i] for i, k in enumerate(h)}
C = dict(enc="#1a202c", new="#2b6cb0", old="#c53030", imu="#38a169", eo="#d69e2e")
def still_mask(d):
    E = np.stack([d[f"enc{j}"] for j in range(1, 6)], 1); n = len(E); s = np.zeros(n, bool)
    for i in range(50, n - 50): s[i] = np.all(np.abs(E[i-50:i+51] - E[i]).max(0) < 0.15)
    return s
def metrics(d, key):
    s = still_mask(d); E = np.stack([d[f"enc{j}"] for j in range(1, 6)], 1); X = np.stack([d[f"{key}{j}"] for j in range(1, 6)], 1)
    err = X - E; st = np.abs(err[s])
    idx = np.arange(4, len(E) - 1, 5); mv = ~s[idx]                      # step just before each encoder reading
    track = np.sqrt(np.mean((X[idx][mv] - E[idx + 1][mv]) ** 2))
    return st.mean(), st.max(), track
rows = []
for tag in ["clean"]:
    o, n = load(f"{D}/old_{tag}.csv"), load(f"{D}/new_{tag}.csv")
    for name, d, k in [("current UKF", o, "est"), ("proposed KF", n, "est"), ("encoders only", n, "encOnly")]:
        rows.append((tag, name) + metrics(d, k))
print("\nReplay of the 2026-12-10 recording (79 s, 3 passes, speed 10)")
print(f"{'data':7s} {'filter':14s} {'still mean':>11s} {'still max':>10s} {'moving: vs next encoder rms':>28s}")
for r in rows: print(f"{r[0]:7s} {r[1]:14s} {r[2]:10.3f}° {r[3]:9.3f}° {r[4]:27.3f}°")

# ---- Fig 1: clean replay, error vs encoder per joint, current vs proposed
o, n = load(f"{D}/old_clean.csv"), load(f"{D}/new_clean.csv")
fig, ax = plt.subplots(5, 1, figsize=(13, 11), sharex=True)
for j in range(5):
    ax[j].plot(o["t"], o[f"est{j+1}"] - o[f"enc{j+1}"], color=C["old"], lw=1, label="current UKF − encoder")
    ax[j].plot(n["t"], n[f"est{j+1}"] - n[f"enc{j+1}"], color=C["new"], lw=1, label="proposed KF − encoder")
    ax[j].plot(n["t"], n[f"imu{j+1}"] - n[f"enc{j+1}"], color=C["imu"], lw=0.6, alpha=.5, label="IMU angle − encoder")
    ax[j].set_ylabel(f"J{j+1} [deg]"); ax[j].grid(alpha=.3); ax[j].set_ylim(-3, 3)
ax[0].legend(loc="upper right", ncol=3, fontsize=8); ax[-1].set_xlabel("time [s]")
fig.suptitle("Replay, no faults: filter estimate minus encoder (encoders = ground truth)"); fig.tight_layout(); fig.savefig(f"{OUT}/1_replay_clean_error.png", dpi=110); plt.close(fig)

# ---- Fig 2: faults, zoom per fault
RUN = {15.0: 1, 31.27: 2, 45.0: 3, 60.0: 4}
F = [(15.0, 5, "1) one zero WRIST packet"), (31.27, 5, "2) WRIST missing 1 s, returns restarted (heading 60° off)"),
     (45.0, None, "3) no encoder readings for 1 s"), (60.0, 3, "4) FOREARM heading snaps 170° and stays")]
fig, ax = plt.subplots(2, 4, figsize=(18, 8))
for c, (t0, j, title) in enumerate(F):
    o, n = load(f"{D}/old_fault{RUN[t0]}.csv"), load(f"{D}/new_fault{RUN[t0]}.csv")
    m = (n["t"] > t0 - 1.0) & (n["t"] < t0 + 3.0)
    if j is None: j = 1 + int(np.argmax([np.ptp(n[f"enc{k}"][m]) for k in range(1, 6)]))
    a = ax[0, c]; t = n["t"][m]
    a.plot(t, n[f"enc{j}"][m], color=C["enc"], lw=2.2, label="encoder (truth)")
    a.plot(t, n[f"imu{j}"][m], color=C["imu"], lw=1, alpha=.7, label="IMU angle")
    a.plot(t, n[f"est{j}"][m], color=C["new"], lw=1.4, label="proposed KF")
    a.plot(o["t"][m], o[f"est{j}"][m], color=C["old"], lw=1.2, ls="--", label="current UKF")
    if c == 2: a.plot(t, n[f"encOnly{j}"][m], color=C["eo"], lw=1.2, ls=":", label="encoders only")
    a.axvspan(t0, t0 + (1.0 if c in (1, 2) else 0.02), color="#fbd38d", alpha=.35)
    lo, hi = n[f"enc{j}"][m].min(), n[f"enc{j}"][m].max(); a.set_ylim(lo - 4, hi + 4)
    a.set_title(title, fontsize=9); a.set_ylabel(f"J{j} [deg]"); a.grid(alpha=.3)
    if c == 0: a.legend(fontsize=7, loc="best")
    b = ax[1, c]
    b.plot(t, n[f"est{j}"][m] - n[f"enc{j}"][m], color=C["new"], lw=1.4, label="proposed − encoder")
    b.plot(o["t"][m], o[f"est{j}"][m] - o[f"enc{j}"][m], color=C["old"], lw=1.2, ls="--", label="current − encoder")
    if c == 2: b.plot(t, n[f"encOnly{j}"][m] - n[f"enc{j}"][m], color=C["eo"], lw=1.2, ls=":", label="encoders only − encoder")
    if "rej1" in n: b.plot(t, n[f"rej{j}"][m] * 1.0, color="#dd6b20", lw=1, label=f"gate rejected J{j} IMU (=1)")
    if c == 1: b.plot(t, n["recal_wrist"][m] * 0.5, color="#805ad5", lw=1, label="recalibration flag (×0.5)")
    b.axvspan(t0, t0 + (1.0 if c in (1, 2) else 0.02), color="#fbd38d", alpha=.35)
    b.set_ylim(-2, 2); b.grid(alpha=.3); b.set_xlabel("time [s]"); b.set_ylabel("error [deg]"); b.legend(fontsize=7, loc="lower left")
fig.suptitle("Injected faults (same data, same faults for both filters)"); fig.tight_layout(); fig.savefig(f"{OUT}/2_replay_faults.png", dpi=110); plt.close(fig)
print("\nFault windows (fault start .. +3 s): largest |estimate − encoder| [deg]")
for t0, j, title in F:
    o, n = load(f"{D}/old_fault{RUN[t0]}.csv"), load(f"{D}/new_fault{RUN[t0]}.csv")
    m = (n["t"] >= t0) & (n["t"] < t0 + 3.0)
    if j is None: j = 1 + int(np.argmax([np.ptp(n[f"enc{k}"][m]) for k in range(1, 6)]))
    js = range(1, 6)
    e_new = max(np.abs(n[f"est{k}"][m] - n[f"enc{k}"][m]).max() for k in js)
    e_old = max(np.abs(o[f"est{k}"][m] - o[f"enc{k}"][m]).max() for k in js)
    e_eo = max(np.abs(n[f"encOnly{k}"][m] - n[f"enc{k}"][m]).max() for k in js)
    rej = sum(int(n[f"rej{k}"][m].sum()) for k in js) if "rej1" in n else 0
    print(f"  {title:58s} proposed {e_new:5.2f}   current {e_old:5.2f}   encoders-only {e_eo:5.2f}   | IMU readings rejected by gate: {rej}")

# ---- Fig 3: live run
p = "logs/live_kf_20261210.csv"
if os.path.exists(p):
    L = load(p); t = L["t"]; ok = L["enc1"] != 0
    act = (L["phase"] > 0)
    fig, ax = plt.subplots(6, 1, figsize=(13, 14), sharex=True)
    for j in range(5):
        a = ax[j]
        a.plot(t, L[f"enc{j+1}"], color=C["enc"], lw=2, label="encoder")
        a.plot(t, L[f"imu{j+1}"], color=C["imu"], lw=1, alpha=.8, label="IMU angle")
        a.plot(t, L[f"kf{j+1}"], color=C["new"], lw=1, label="proposed KF")
        a.set_ylabel(f"J{j+1} [deg]"); a.grid(alpha=.3)
        for ph in np.unique(L["phase"]):
            s = t[L["phase"] == ph]
            if len(s) and ph > 0: a.axvline(s[0], color="gray", lw=.6, alpha=.6)
    ax[0].legend(loc="upper right", ncol=3, fontsize=8)
    a = ax[5]
    for j in range(5): a.plot(t, L[f"off{j+1}"], lw=1, label=f"J{j+1} IMU offset")
    a.set_ylabel("learned offset [deg]"); a.grid(alpha=.3); a.legend(ncol=5, fontsize=8); a.set_xlabel("time [s] (gray lines: sweep passes; t<~30 s = Start() incl. calibration sweep)")
    fig.suptitle("Live run of the proposed code on the arm (ESP32 reset first)"); fig.tight_layout(); fig.savefig(f"{OUT}/3_live_run.png", dpi=110); plt.close(fig)
    m = act & ok; s = still_mask({f"enc{j}": L[f"enc{j}"] for j in range(1, 6)})
    E = np.stack([L[f"enc{j}"] for j in range(1, 6)], 1); K = np.stack([L[f"kf{j}"] for j in range(1, 6)], 1); I = np.stack([L[f"imu{j}"] for j in range(1, 6)], 1)
    print(f"\nLive run ({t[-1]:.0f} s): after Start(), KF − encoder: still mean {np.abs(K-E)[m & s].mean():.3f}° max {np.abs(K-E)[m & s].max():.3f}° | moving rms {np.sqrt(np.mean((K-E)[m & ~s]**2)):.3f}°")
    print("  IMU angle − encoder after Start() [deg]  J1..J5 mean:", " ".join(f"{v:+.2f}" for v in (I-E)[m].mean(0)), "| std:", " ".join(f"{v:.2f}" for v in (I-E)[m].std(0)))
    print("  missing-IMU samples:", {k: int(L[f'miss_{k}'].sum()) for k in ['arm','wrist','base','fore']}, " recalibration flags raised:", {k: int(L[f'recal_{k}'].max()) for k in ['arm','wrist','base','fore']})

# ---- Fig 4: live J5 event zoom (wrist heading moved after the Start() tare)
if os.path.exists(p) and "rej5" in L:
    m = (L["t"] > 26) & (L["t"] < 48); t = L["t"][m]
    fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    ax[0].plot(t, L["enc5"][m], color=C["enc"], lw=2, label="encoder J5 (truth)")
    ax[0].plot(t, L["imu5"][m], color=C["imu"], lw=1, label="IMU J5 angle")
    ax[0].plot(t, L["kf5"][m], color=C["new"], lw=1.2, label="proposed KF J5")
    ax[0].set_ylabel("J5 [deg]"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
    ax[1].plot(t, L["kf5"][m] - L["enc5"][m], color=C["new"], lw=1.2, label="KF − encoder")
    ax[1].plot(t, L["off5"][m], color="#805ad5", lw=1.2, label="learned J5 IMU offset")
    ax[1].set_ylabel("[deg]"); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
    ax[2].fill_between(t, 0, L["rej5"][m], step="mid", color="#dd6b20", alpha=.6, label="gate rejected J5 IMU")
    ax[2].plot(t, L["dis5"][m] * 0.5, color="#c53030", lw=1.5, label="'J5 IMU disagrees' flag (×0.5)")
    ax[2].set_ylabel("flags"); ax[2].legend(fontsize=8); ax[2].set_xlabel("time [s] (Start() tared at ~28 s)"); ax[2].grid(alpha=.3)
    fig.suptitle("Live run: wrist heading moved ~11° about 2 s after the tare (wrist magnetometer calibration was still 2 of 3)")
    fig.tight_layout(); fig.savefig(f"{OUT}/4_live_J5_event.png", dpi=110); plt.close(fig)
    q = "logs/live_kf_20261210_nogate.csv"
    if os.path.exists(q):
        N = load(q); mm = N["phase"] > 0; s2 = still_mask({f"enc{j}": N[f"enc{j}"] for j in range(1, 6)})
        E = np.stack([N[f"enc{j}"] for j in range(1, 6)], 1); K = np.stack([N[f"kf{j}"] for j in range(1, 6)], 1)
        print(f"Live run 1 (before the gate was added, no IMU events): KF − encoder still mean {np.abs(K-E)[mm & s2].mean():.3f}° max {np.abs(K-E)[mm & s2].max():.3f}°, moving rms {np.sqrt(np.mean((K-E)[mm & ~s2]**2)):.3f}°, worst {np.abs(K-E)[mm].max():.2f}°")
    K = np.stack([L[f"kf{j}"] for j in range(1, 6)], 1); E = np.stack([L[f"enc{j}"] for j in range(1, 6)], 1); mm = L["phase"] > 0
    print(f"Live run 2 (final code, J5 event): worst |KF − encoder| per joint:", np.abs(K-E)[mm].max(0).round(2), " J5 rejections:", int(L['rej5'].sum()))
