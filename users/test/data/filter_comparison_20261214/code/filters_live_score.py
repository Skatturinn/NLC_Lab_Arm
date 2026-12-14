#!/usr/bin/env python3
"""filters_live_score.py LOG: score build/filters_live output (dropout error vs the hidden encoders)."""
import sys, numpy as np, pandas as pd
d = pd.read_csv(sys.argv[1]).iloc[:-1]; t = d.t_s.values
E = d[[f'enc{j}' for j in range(1, 6)]].values
k = 20; mov = np.r_[np.zeros(k, bool), np.any(np.abs(E[k:] - E[:-k]) > 0.3, axis=1)]
drop = d['drop'].values == 1
tin = np.mod(t, 12.0) - 9.0
r = lambda x: np.sqrt(np.mean(x**2))
print(f"{t[-1]:.0f} s, {drop.sum()/100:.0f} s of dropouts; IMU reading age median {d.imu_age_ms.median():.0f} ms, encoder age median {d.enc_age_ms.median():.0f} ms")
for n in [c[:-6] for c in d.columns if c.endswith('_drop1')]:
    D = d[[f'{n}_drop{j}' for j in range(1, 6)]].values - E
    full = f'{n}_full1' in d.columns
    F = d[[f'{n}_full{j}' for j in range(1, 6)]].values - E if full else D * np.nan
    m = drop & mov
    print(f"{n:6s} dropout while moving: 1st second rms {r(D[m & (tin < 1)]):.3f} | all 3 s rms {r(D[m]):.3f} worst {np.abs(D[m]).max():.2f} | J1..J5",
          np.round(np.sqrt((D[m]**2).mean(0)), 2), f"| full filter vs encoders rms {r(F[mov & ~drop]):.3f}")
    if full:
        st = ~mov; steps = np.diff(d[[f'{n}_full{j}' for j in range(1, 6)]].values, axis=0)[st[1:]]
        print(f"        still jitter {1000*r(steps):.1f} mdeg/step")
s = d[[f'ekf_{x}' for x in ['psi_a', 'psi_f', 'psi_w', 'b2', 'b3', 'b4', 'c_a', 'c_f', 'c_w']]].iloc[-1].values
print('EKF end: heading drift psi', np.round(s[:3], 2), ' backlash width b', np.round(s[3:6], 2), ' IMU tilt c', np.round(s[6:], 2))
L = d[[f'ekf_link{j}' for j in range(1, 6)]].values
print('EKF link - encoder (what the IMUs change in the state): rms', np.round(np.sqrt(((L - E)**2)[~drop].mean(0)), 2), ' max', np.round(np.abs(L - E)[~drop].max(0), 2))
