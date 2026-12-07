# -*- coding: utf-8 -*-
"""A10: 抖振的“指纹” —— 5-60 Hz 细谱、高通后力矩的自相关周期、抖动与步态相位的关系。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", 2.0), ("kd0.5", 0.5), ("kd1.0", 1.0)]


def welch(x, fs, nper):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper]
        s = (s - s.mean()) * w
        acc += np.abs(np.fft.rfft(s)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


for name, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    tau = d["tau"][:, 12:16]; dq = d["dq"][:, 12:16]
    el = d["el"] / 1000.0
    # 只取 |dq|>3 的段（轮在转）拼接（允许不连续，只用于统计谱）
    m = np.abs(dq).max(axis=1) > 3.0
    x = tau[m, 1]
    print(f"\n===== {name} kd={kd}  n={len(x)}")
    f, P = welch(x, 500.0, 1024)
    sel = (f >= 4) & (f <= 70)
    fs_, Ps = f[sel], P[sel]
    # 找局部峰
    pk = [(fs_[i], Ps[i]) for i in range(1, len(Ps) - 1) if Ps[i] > Ps[i - 1] and Ps[i] > Ps[i + 1]]
    pk = sorted(pk, key=lambda t: -t[1])[:8]
    print("   top peaks 4-70Hz (Hz, PSD):", [(round(a, 1), float(f"{b:.2g}")) for a, b in pk])
    # 自相关（高通 3Hz 后）
    xh = x - np.convolve(x, np.ones(51) / 51, mode="same")
    xh = xh[50:-50]
    xh = (xh - xh.mean()) / (xh.std() + 1e-9)
    ac = np.correlate(xh, xh, mode="full")[len(xh) - 1:]
    ac /= ac[0]
    # 第一个过零点 -> 半周期
    zc = np.where(ac[5:200] < 0)[0]
    print(f"   autocorr first zero at {zc[0] + 5 if len(zc) else 'n/a'} ms -> period ~{2*(zc[0]+5) if len(zc) else 0} ms "
          f"({1000/(2*(zc[0]+5)):.1f} Hz)" if len(zc) else "   no zero crossing")
    print("   ac[2..40ms]:", np.round(ac[1:21], 2))
