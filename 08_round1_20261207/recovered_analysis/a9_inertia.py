# -*- coding: utf-8 -*-
"""A9b: 轮系等效惯量 J：J*dω/dt = tau - tau_load，空载段 tau_load≈0 -> J≈tau/(dω/dt)。稳健回归。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", 2.0), ("kd0.5", 0.5), ("kd1.0", 1.0)]
DT = 0.002


def smooth(x, win=7):
    return np.convolve(x, np.ones(win) / win, mode="same")


for name, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    dq = d["dq"][:, 12:16]; tau = d["tau"][:, 12:16]
    el = d["el"] / 1000.0
    print(f"\n===== {name} kd={kd}  (dt median {np.median(np.diff(el))*1000:.2f} ms)")
    for ch in range(4):
        w = smooth(dq[:, ch], 7)
        ddw = np.gradient(w, DT)
        free = (np.abs(tau[:, ch]) < 0.6) & (np.abs(dq[:, ch]) > 3.0) & (np.abs(ddw) > 30)
        n0 = int(free.sum())
        if n0 < 100:
            print(f"  wheel{ch}: free samples {n0} (too few)"); continue
        X = ddw[free].astype(float); Y = tau[free].astype(float)
        keep = np.ones(len(X), bool)
        for _ in range(5):
            A = np.column_stack([X, np.ones(len(X))])
            coef, *_ = np.linalg.lstsq(A, Y, rcond=None)
            r = Y - A @ coef
            keep = np.abs(r) < max(1.5 * r.std(), 0.10)
            if keep.all() or keep.sum() < 50:
                break
            X, Y = X[keep], Y[keep]
        A = np.column_stack([X, np.ones(len(X))])
        coef, *_ = np.linalg.lstsq(A, Y, rcond=None)
        r = Y - A @ coef
        print(f"  wheel{ch}: free_n={n0:6d} kept={len(Y):5d}  J={coef[0]:+.4f} kg m^2  "
              f"offset={coef[1]:+.3f} Nm  R2={1 - r.var()/Y.var():.2f}")
