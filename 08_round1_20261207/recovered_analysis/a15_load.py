# -*- coding: utf-8 -*-
# A15: is the HF chatter concentrated in the UNLOADED (swing) phase?
# Load proxy = low-passed |tau| (a loaded wheel must produce torque to hold speed).
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    tau = z["tau_w"]; mea = z["mea_w"]; gp = z["gyro"]
    k = np.ones(51) / 51                      # 51 ms low-pass
    load = np.apply_along_axis(lambda x: np.convolve(x, k, mode="same"), 0, np.abs(tau))
    hf = tau - np.apply_along_axis(lambda x: np.convolve(x, k, mode="same"), 0, tau)
    moving = np.abs(mea).max(axis=1) > 3.0
    print(f"\n== {n} kd={kd}  moving samples={moving.sum()}")
    for lab, m in (("unloaded (load<p25)", load.mean(axis=1) < np.percentile(load.mean(axis=1)[moving], 25)),
                   ("medium", None),
                   ("loaded (load>p75)", load.mean(axis=1) > np.percentile(load.mean(axis=1)[moving], 75))):
        if m is None:
            lo = np.percentile(load.mean(axis=1)[moving], 25)
            hi = np.percentile(load.mean(axis=1)[moving], 75)
            lm = load.mean(axis=1)
            m = moving & (lm >= lo) & (lm <= hi)
        m = m & moving
        print(f"   {lab:22s} n={int(m.sum()):6d}  |tau|_lp={load.mean(axis=1)[m].mean():5.2f} Nm  "
              f"HFtau_rms={hf[m].std(axis=0).mean():5.3f} Nm  |dq|mean={np.abs(mea[m]).mean():5.2f} rad/s")
