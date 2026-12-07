# -*- coding: utf-8 -*-
"""A8: 用 Welch 互谱估计轮速闭环传递函数 H = dq_meas/dq_cmd：
      |H| 的 -3dB 频率给出闭环带宽 wc=kd/J；相位斜率给出环路纯时延 Td。
      并在 |tau| 小（轮子空载/抬起）与 |tau| 大（承重）两种工况下分别统计。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 1000.0                       # 1ms 栅格
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd0.5", "20261203-180622_lowjit15b", 0.5),
        ("kd1.0", "20261203-183041_lowjit15b", 1.0)]
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"


def read_cmd(path):
    mono = []; tk = []; d = []; k = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            r = np.zeros(16); rk = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                r[int(p[o])] = float(p[o + 3]); rk[int(p[o])] = float(p[o + 5])
            mono.append(int(p[1])); tk.append(int(p[2])); d.append(r); k.append(rk)
    return np.array(mono), np.array(tk), np.array(d), np.array(k)


def csd(x, y, nper=2048, fs=FS):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    Sxy = np.zeros(nper // 2 + 1, dtype=complex); Sxx = np.zeros(nper // 2 + 1); Syy = np.zeros(nper // 2 + 1)
    for i in range(n):
        xs = (x[i * step:i * step + nper] - x[i * step:i * step + nper].mean()) * w
        ys = (y[i * step:i * step + nper] - y[i * step:i * step + nper].mean()) * w
        X = np.fft.rfft(xs); Y = np.fft.rfft(ys)
        Sxy += X.conj() * Y; Sxx += np.abs(X) ** 2; Syy += np.abs(Y) ** 2
    f = np.fft.rfftfreq(nper, 1 / fs)
    return f, Sxy / n, Sxx / n, Syy / n


for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    tick = d["tick"]; dqm = d["dq"]; taum = d["tau"]
    mono, tk, cmdc, kdc = read_cmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    tk0 = max(tk[0], tick[0]); tk1 = min(tk[-1], tick[-1])
    grid = np.arange(tk0, tk1, 1)
    def itp(tt, vv):
        o = np.argsort(tt); return np.interp(grid, tt[o], vv[o])
    cmd = np.column_stack([itp(tk, cmdc[:, w]) for w in range(12, 16)])
    mea = np.column_stack([itp(tick, dqm[:, w]) for w in range(12, 16)])
    tau = np.column_stack([itp(tick, taum[:, w]) for w in range(12, 16)])
    kdw = np.column_stack([itp(tk, kdc[:, w]) for w in range(12, 16)])
    print(f"\n===== {name}  kd={kd}   samples={len(grid)}")
    for lab, mask_rng in (("全段", None), ("|cmd|>3 且 kd 稳定", "big")):
        if mask_rng is None:
            sel = np.ones(len(grid), bool)
        else:
            sel = (np.abs(cmd).max(axis=1) > 3.0) & (np.abs(kdw[:, 0] - kd) < 1e-3)
        for ch in range(1):
            x = cmd[sel, ch]; y = mea[sel, ch]
            if len(x) < 8192:
                print("   too short"); continue
            f, Sxy, Sxx, Syy = csd(x, y)
            H = Sxy / np.maximum(Sxx, 1e-12)
            coh = np.abs(Sxy) ** 2 / np.maximum(Sxx * Syy, 1e-12)
            mag = np.abs(H); ph = np.degrees(np.unwrap(np.angle(H)))
            print(f"   [{lab}] wheel{ch}: n={len(x)}")
            print("     f[Hz] |  " + " ".join(f"{ff:6.1f}" for ff in [1, 2, 3, 5, 8, 12, 20, 30, 50, 80, 120, 200]))
            print("     |H|   |  " + " ".join(f"{m:6.2f}" for m in np.interp([1, 2, 3, 5, 8, 12, 20, 30, 50, 80, 120, 200], f, mag)))
            print("     ph[deg]| " + " ".join(f"{p:6.0f}" for p in np.interp([1, 2, 3, 5, 8, 12, 20, 30, 50, 80, 120, 200], f, ph)))
            print("     coh   |  " + " ".join(f"{c:6.2f}" for c in np.interp([1, 2, 3, 5, 8, 12, 20, 30, 50, 80, 120, 200], f, coh)))
            # -3dB 点（|H| 从低频平台下降 0.707 倍）
            plat = np.median(mag[(f > 0.5) & (f < 2)])
            idx = np.where((f > 0.5) & (mag < 0.707 * plat))[0]
            print(f"     low-freq |H|={plat:.2f}; -3dB @ {f[idx[0]]:.1f} Hz" if len(idx) else "     no -3dB in band")
            # 相位斜率 -> 时延（用相干>0.5 的高频段，扣除 -90 度积分项）
            m = (f > 10) & (coh > 0.5)
            if m.sum() > 5:
                A = np.column_stack([f[m] * 2 * np.pi, np.ones(m.sum())])
                coef, *_ = np.linalg.lstsq(A, np.radians(ph[m]), rcond=None)
                print(f"     phase slope fit (10Hz..): Td = {-coef[0]*1000:.1f} ms (residual phase {np.degrees(coef[1]):.0f} deg)")
