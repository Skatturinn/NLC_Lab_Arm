#!/usr/bin/env python3
"""gyro_outage_len.py LOG...: gyro speed on/off for 1, 3, 5 s encoder outages, plus still jitter (filter sd while held)."""
import sys, os, numpy as np
sys.argv, logs = [sys.argv[0]], sys.argv[1:]
src = open(os.path.join(os.path.dirname(__file__), "gyro_grid.py")).read().split("logs = sys.argv")[0]
exec(src)
Ls = [augment(l, k) for k, l in enumerate(logs)]
for name, ug in (("IMU angles only", False), ("+ gyro speed", True)):
    out = []
    for gl in (1.0, 3.0, 5.0):
        errs = []
        for L in Ls:
            for ph in (0.0, 4.0):
                th, _, gap = run(L, ug, 15, 3.0, (10.0, gl, ph), 1000.0)
                errs.append((th - L["E"])[gap & L["mov"]])
        e = np.vstack(errs); out.append(f"{gl:.0f} s outage rms {rms(e):.2f} worst {np.max(np.abs(e)):.1f}")
    jit = []
    for L in Ls:
        th, _, _ = run(L, ug, 15, 3.0, None, 1000.0)
        st = ~L["mov"]; d = np.diff(th, axis=0)[st[1:]]
        jit.append(np.sqrt(np.mean(d**2)))
    print(f"{name:16s} | " + " | ".join(out) + f" | still jitter {np.mean(jit)*1000:.1f} mdeg/step", flush=True)
