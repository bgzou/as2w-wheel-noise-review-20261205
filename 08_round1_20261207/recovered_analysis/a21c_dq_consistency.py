# -*- coding: utf-8 -*-
# A21c: dq vs q consistency, with per-window LINEAR DETREND (a wheel turning at 8 rad/s has a
# huge ramp inside a 512 ms window; without detrending its spectral leakage fakes an HF floor).
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 500.0


def welch_detrended(x, fs=FS, nper=512):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    acc = np.zeros(nper // 2 + 1)
    t = np.arange(nper)
    for i in range(n):
        s = x[i * step:i * step + nper].astype(float)
        # 去掉线性趋势（斜率项会泄漏到整个频段）
        A = np.column_stack([t - t.mean(), np.ones(nper)])
        coef, *_ = np.linalg.lstsq(A, s, rcond=None)
        s = s - A @ coef
        acc += np.abs(np.fft.rfft(s * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


for n, kd in (("kd2.0", 2.0), ("kd0.5", 0.5)):
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    q = d["q"][:, 12:16]; dq = d["dq"][:, 12:16]
    mv = np.abs(dq).max(axis=1) > 3.0
    idx = np.where(mv)[0]
    runs = [r for r in np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(r) >= 1024]
    print(f"\n===== {n} kd={kd}  连续块 {len(runs)}")
    for ch in range(4):
        Pq = Pd = None
        for r in runs:
            s = slice(r[0], r[-1] + 1)
            f, a = welch_detrended(q[s, ch]); Pq = a if Pq is None else Pq + a
            f, b = welch_detrended(dq[s, ch]); Pd = b if Pd is None else Pd + b
        Pq /= len(runs); Pd /= len(runs)
        w = 2 * np.pi * f
        print(f"  wheel{ch}:")
        for lo, hi in ((10, 20), (20, 40), (40, 80), (80, 160), (160, 240)):
            m = (f >= lo) & (f < hi) & (w > 0)
            r_dq = float(np.sqrt(np.trapezoid(Pd[m], f[m])))
            r_q = float(np.sqrt(np.trapezoid(Pq[m], f[m])))
            r_pred = float(np.sqrt(np.trapezoid((w ** 2 * Pq)[m], f[m])))
            print(f"     {lo:3d}-{hi:3d} Hz: dq实测={r_dq:6.3f} rad/s | q={r_q:.2e} rad "
                  f"-> 应有 dq={r_pred:6.3f} | 实测/应有={r_dq/max(r_pred,1e-12):5.2f}")
