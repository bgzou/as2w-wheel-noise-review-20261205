# -*- coding: utf-8 -*-
# A21: is the 40-200 Hz wheel-speed ripple REAL rotation, or an artifact of the driver's
# dq estimate?  Physics: if dq is the true derivative of q, then |dq(f)| = 2*pi*f*|q(f)|.
# Compare the reported dq PSD against omega*|q PSD|.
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
    print(f"\n===== {n} kd={kd}  (walking samples {int(mv.sum())})")
    for ch in range(4):
        f, Pq = welch(q[mv, ch])
        _, Pd = welch(dq[mv, ch])
        w = 2 * np.pi * f
        pred = (w * np.sqrt(Pq)) ** 2          # 若 dq 真是 q 的导数，应有的 dq 谱
        rows = []
        for lo, hi in ((20, 40), (40, 80), (80, 160), (160, 240)):
            m = (f >= lo) & (f < hi) & (w > 0)
            if m.sum() < 2:
                continue
            r_dq = np.sqrt(np.trapezoid(Pd[m], f[m]))          # 实测 dq 带内 RMS
            r_pred = np.sqrt(np.trapezoid(pred[m], f[m]))      # 由 q 推出的 dq 带内 RMS
            rows.append((f"{lo}-{hi}", r_dq, r_pred, r_dq / max(r_pred, 1e-9)))
        print(f"  wheel{ch}:  q 的 HF 幅值对应的 dq vs 实测 dq  [rad/s RMS]")
        for band, a, b, r in rows:
            print(f"     {band:>8s} Hz:  实测 dq={a:7.3f}   由 q 反推={b:7.3f}   比值={r:6.2f}"
                  f"{'   <-- dq 含伪噪声' if r > 3 else ''}")
