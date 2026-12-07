# -*- coding: utf-8 -*-
# A16: load proxy from the LEG (calf joint torque), independent of the wheel torque.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CALF = {12: 2, 13: 5, 14: 8, 15: 11}   # wheel slot -> calf slot (DDS order)
for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    raw = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    tk_low = raw["tick"]; tau_all = raw["tau"]; dq_all = raw["dq"]
    grid = z["grid"]
    o = np.argsort(tk_low)
    def itp(v):
        return np.interp(grid, tk_low[o], v[o])
    k = np.ones(51) / 51
    print(f"\n== {n} kd={kd}")
    for w, calf in CALF.items():
        load = np.convolve(np.abs(itp(tau_all[:, calf])), k, mode="same")
        tau = z["tau_w"][:, w - 12]
        hf = tau - np.convolve(tau, k, mode="same")
        mea = z["mea_w"][:, w - 12]
        mv = np.abs(mea) > 3.0
        if mv.sum() < 1000:
            continue
        p = np.percentile(load[mv], [25, 75])
        unl = mv & (load < p[0]); lod = mv & (load > p[1])
        print(f"   wheel{w}/calf{calf}: |tau_calf| p50={np.median(load[mv]):5.2f}  "
              f"UNLOADED n={int(unl.sum()):5d} HF={hf[unl].std():5.3f}  "
              f"LOADED n={int(lod.sum()):5d} HF={hf[lod].std():5.3f}  ratio={hf[unl].std()/max(hf[lod].std(),1e-9):.2f}")
