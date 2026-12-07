# -*- coding: utf-8 -*-
"""A9c: 轮系等效惯量 J（稳健）：空载段逐样本 J_i = tau_i / (dω/dt)_i，取中位数与 IQR。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", 2.0), ("kd0.5", 0.5), ("kd1.0", 1.0)]
DT = 0.002


def smooth(x, win=7):
    return np.convolve(x, np.ones(win) / win, mode="same")


allJ = {}
for name, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    dq = d["dq"][:, 12:16]; tau = d["tau"][:, 12:16]
    print(f"\n===== {name} kd={kd}")
    Js = []
    for ch in range(4):
        w = smooth(dq[:, ch], 7)
        ddw = np.gradient(w, DT)
        free = (np.abs(tau[:, ch]) < 0.6) & (np.abs(dq[:, ch]) > 3.0) & (np.abs(ddw) > 40)
        n0 = int(free.sum())
        if n0 < 100:
            print(f"  wheel{ch}: free_n={n0} too few"); continue
        Ji = tau[free, ch] / ddw[free]
        Ji = Ji[np.abs(Ji) < 1.0]
        J = np.median(Ji); q1, q3 = np.percentile(Ji, [25, 75])
        Js.append(J)
        print(f"  wheel{ch}: free_n={n0:6d}  J_med={J:+.4f}  IQR=[{q1:+.4f},{q3:+.4f}]  "
              f"n(|J|<1)={len(Ji)}  -> tau_loop=J/kd={1000*J/kd:5.2f} ms")
    if Js:
        Jm = float(np.median(Js)); allJ[name] = Jm
        print(f"  ==> {name}: J_eff = {Jm:.4f} kg m^2 ; 闭环时间常数 tau=J/kd = {1000*Jm/kd:.2f} ms "
              f"; 带宽 fc = kd/(2*pi*J) = {kd/(2*np.pi*Jm):.1f} Hz")
print("\n汇总:", {k: round(v, 4) for k, v in allJ.items()})
