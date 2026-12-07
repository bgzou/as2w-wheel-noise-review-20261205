# -*- coding: utf-8 -*-
# A21b: same question, done right -- only CONTIGUOUS blocks (concatenating scattered samples
# creates fake HF energy because q drifts between blocks).
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 500.0


def welch(x, fs=FS, nper=512):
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
    q = d["q"][:, 12:16]; dq = d["dq"][:, 12:16]
    mv = np.abs(dq).max(axis=1) > 3.0
    idx = np.where(mv)[0]
    runs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
    runs = [r for r in runs if len(r) >= 1024]
    print(f"\n===== {n} kd={kd}  连续块 {len(runs)} 段, 共 {sum(len(r) for r in runs)} 帧")
    for ch in range(4):
        Pq = Pd = None
        for r in runs:
            s = slice(r[0], r[-1] + 1)
            f, a = welch(q[s, ch]); Pq = a if Pq is None else Pq + a
            f, b = welch(dq[s, ch]); Pd = b if Pd is None else Pd + b
        Pq /= len(runs); Pd /= len(runs)
        w = 2 * np.pi * f
        print(f"  wheel{ch}:")
        for lo, hi in ((10, 20), (20, 40), (40, 80), (80, 160), (160, 240)):
            m = (f >= lo) & (f < hi) & (w > 0)
            r_dq = float(np.sqrt(np.trapezoid(Pd[m], f[m])))
            r_q = float(np.sqrt(np.trapezoid(Pq[m], f[m])))          # q 的带内 RMS [rad]
            r_pred = float(np.sqrt(np.trapezoid((w ** 2 * Pq)[m], f[m])))  # 该 q 对应的 dq
            print(f"     {lo:3d}-{hi:3d} Hz: dq实测={r_dq:6.3f} rad/s | q带内={r_q:.2e} rad "
                  f"-> 应有 dq={r_pred:6.3f} | 实测/应有={r_dq/max(r_pred,1e-12):5.2f}")
