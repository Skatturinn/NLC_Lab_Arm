# long_sweep_report.py : the 3 live runs with the longer calibration sweep (logs/live_kf_long{1,2,3}.csv)
import numpy as np, matplotlib, re, os; matplotlib.use("Agg"); import matplotlib.pyplot as plt
def load(p):
    with open(p) as f: h = f.readline().strip().split(",")
    a = np.loadtxt(p, delimiter=",", skiprows=1); return {k: a[:, i] for i, k in enumerate(h)}
def still_mask(d):
    E = np.stack([d[f"enc{j}"] for j in range(1, 6)], 1); n = len(E); s = np.zeros(n, bool)
    for i in range(50, n - 50): s[i] = np.all(np.abs(E[i-50:i+51] - E[i]).max(0) < 0.15)
    return s
runs = [k for k in (1, 2, 3) if os.path.exists(f"logs/live_kf_long{k}.csv")]
fig, ax = plt.subplots(len(runs), 2, figsize=(17, 4.2 * len(runs)), squeeze=False)
for r, k in enumerate(runs):
    L = load(f"logs/live_kf_long{k}.csv"); con = open(f"logs/live_kf_long{k}_console.txt").read()
    t = L["t"]; m = L["phase"] > 0; t_start = t[m][0]
    sweep = con.split("RobotInterface successfully started")[0]
    passes = re.findall(r"pass (\d+): WRIST mag (\d)(?: \(reached 3\))?, FOREARM mag (\d)", sweep)
    s = still_mask(L)
    E = np.stack([L[f"enc{j}"] for j in range(1, 6)], 1); K = np.stack([L[f"kf{j}"] for j in range(1, 6)], 1); I = np.stack([L[f"imu{j}"] for j in range(1, 6)], 1)
    print(f"\nRun {k}: Start() took {t_start:.0f} s, {len(passes)} sweep pass(es) {[(p[1], p[2]) for p in passes]} (wrist, forearm mag after each)"
          + ("   WARNING printed" if "did not reach 3" in sweep else ""))
    print(f"  after Start(): KF − encoder  still mean {np.abs(K-E)[m & s].mean():.3f}° max {np.abs(K-E)[m & s].max():.3f}° | moving rms {np.sqrt(np.mean((K-E)[m & ~s]**2)):.3f}° | worst per joint {np.abs(K-E)[m].max(0).round(2)}")
    print(f"  IMU angle − encoder std per joint {(I-E)[m].std(0).round(2)} | gate rejections {[int(L[f'rej{j}'][m].sum()) for j in range(1,6)]} | 'disagrees' flags {[int(L[f'dis{j}'].max()) for j in range(1,6)]} | missing {[int(L[f'miss_{n}'].sum()) for n in ['arm','wrist','base','fore']]} | recal flags {[int(L[f'recal_{n}'].max()) for n in ['arm','wrist','base','fore']]}")
    a = ax[r, 0]
    a.plot(t, L["enc5"], color="#1a202c", lw=2, label="encoder J5"); a.plot(t, L["imu5"], color="#38a169", lw=1, label="IMU J5"); a.plot(t, L["kf5"], color="#2b6cb0", lw=1, label="proposed KF J5")
    a.axvline(t_start, color="#c53030", lw=1.2, label="Start() done (tare)"); a.set_ylabel(f"run {k}: J5 [deg]"); a.grid(alpha=.3); a.legend(fontsize=7, loc="lower left")
    a = ax[r, 1]
    for j in range(5): a.plot(t[m], (K-E)[m][:, j], lw=.9, label=f"J{j+1}")
    a.set_ylim(-3, 3); a.set_ylabel("KF − encoder [deg]"); a.grid(alpha=.3); a.legend(fontsize=7, ncol=5, loc="lower left")
ax[-1, 0].set_xlabel("time [s] (Start() incl. sweep, then 2 passes)"); ax[-1, 1].set_xlabel("time [s] (after Start())")
fig.suptitle("Live runs with the longer calibration sweep (ESP32 reset before each run)"); fig.tight_layout(); fig.savefig("plots/5_live_long_sweep.png", dpi=105)
