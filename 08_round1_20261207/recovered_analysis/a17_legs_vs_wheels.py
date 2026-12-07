# -*- coding: utf-8 -*-
# A17: audible-band torque energy: legs (12 joints) vs wheels (4), same session/window selection.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def welch(x, fs, nper=1024):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper]
        acc += np.abs(np.fft.rfft((s - s.mean()) * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


for n, kd in (("kd2.0", 2.0), ("kd0.5", 0.5)):
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    tau = d["tau"]; dq = d["dq"]
    m = np.abs(dq[:, 12:16]).max(axis=1) > 3.0
    out = {}
    for lab, sl in (("legs(12)", slice(0, 12)), ("wheels(4)", slice(12, 16))):
        acc = None
        for ch in range(*sl.indices(35)):
            if len(tau[m, ch]) < 2048:
                continue
            f, P = welch(tau[m, ch], 500.0)
            acc = P if acc is None else acc + P
        acc /= (sl.stop - sl.start)
        bands = {}
        for lo, hi in ((2, 20), (20, 80), (80, 200), (200, 400)):
            mm = (f >= lo) & (f < hi)
            bands[f"{lo}-{hi}"] = float(np.sqrt(np.trapezoid(acc[mm], f[mm])))
        out[lab] = bands
    print(f"\n== {n} kd={kd}  (band RMS of torque, Nm)")
    for lab, b in out.items():
        print(f"   {lab:10s} " + "  ".join(f"{k}: {v:6.3f}" for k, v in b.items()))
