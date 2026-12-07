# -*- coding: utf-8 -*-
"""A4: 轮速/轮力矩/机身角速度的频谱 + 指令-响应互相关（时延），三档 kd 对比。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 500.0
WHEELS = [12, 13, 14, 15]


def load_lowcmd(path):
    """按 slot 重排到 0..15，返回 tick / mono / q / dq / kp / kd / tau。"""
    mono = []; tick = []; state = []
    q = []; dq = []; kp = []; kd = []; tau = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            mono.append(int(p[1])); tick.append(int(p[2])); state.append(p[3])
            rq = np.zeros(16); rdq = np.zeros(16); rkp = np.zeros(16); rkd = np.zeros(16); rtau = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                s = int(p[o])
                rq[s] = float(p[o + 2]); rdq[s] = float(p[o + 3])
                rkp[s] = float(p[o + 4]); rkd[s] = float(p[o + 5]); rtau[s] = float(p[o + 6])
            q.append(rq); dq.append(rdq); kp.append(rkp); kd.append(rkd); tau.append(rtau)
    return (np.array(mono, dtype=np.int64), np.array(tick, dtype=np.int64), np.array(state),
            np.array(q), np.array(dq), np.array(kp), np.array(kd), np.array(tau))


def welch(x, fs, nper=512):
    """简单 Welch（汉宁窗、50% 重叠），返回 f, Pxx（单边）。"""
    x = np.asarray(x, dtype=float)
    x = x - x.mean()
    step = nper // 2
    w = np.hanning(nper)
    nseg = max(1, (len(x) - nper) // step + 1)
    acc = np.zeros(nper // 2 + 1)
    for i in range(nseg):
        seg = x[i * step:i * step + nper] * w
        X = np.fft.rfft(seg)
        acc += (np.abs(X) ** 2)
    acc /= (nseg * (w ** 2).sum())
    f = np.fft.rfftfreq(nper, 1.0 / fs)
    return f, acc


def xcorr_lag(a, b, maxlag):
    """a=输入, b=输出；返回 lag[样本]、归一化相关系数。"""
    a = a - a.mean(); b = b - b.mean()
    n = len(a)
    lags = np.arange(0, maxlag + 1)
    out = []
    for L in lags:
        x = a[:n - L]; y = b[L:]
        d = np.sqrt((x ** 2).sum() * (y ** 2).sum())
        out.append(0.0 if d == 0 else float((x * y).sum() / d))
    return lags, np.array(out)


SESS = [("kd2.0", "20261203-164952_lowjit15b"), ("kd0.5", "20261203-180622_lowjit15b"),
        ("kd1.0", "20261203-183041_lowjit15b")]
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"

for name, sess in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    el = d["el"]; tick = d["tick"]; dqm = d["dq"]; taum = d["tau"]; gyro = d["gyro"]
    lc_mono, lc_tick, lc_state, lc_q, lc_dq, lc_kp, lc_kd, lc_tau = load_lowcmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    # 用 tick 对齐：capture.tick 与 lowcmd.lowstate_tick 同一时钟
    t_lc = (lc_mono - lc_mono[0]) / 1e9
    t_cap = el / 1000.0 - el[0] / 1000.0
    # 让两者共同时基：以 lowcmd 第一帧为 0 时，find offset
    # capture 起点比 lowcmd 起点早约 (lc_mono[0]-...) 未知；用 tick 对齐更稳
    print(f"\n===== {name}: lowcmd {t_lc[-1]:.1f}s, capture {t_cap[-1]:.1f}s, "
          f"tick range lc {lc_tick[0]}..{lc_tick[-1]} cap {tick[0]}..{tick[-1]}")
    # 以 tick 为公共索引，插值到统一 2ms（tick 每 1 = 1ms）
    tk0 = max(lc_tick[0], tick[0]); tk1 = min(lc_tick[-1], tick[-1])
    grid = np.arange(tk0, tk1, 1)          # 1 ms 栅格
    def itp(tt, vv):
        o = np.argsort(tt)
        return np.interp(grid, tt[o], vv[o])
    cmd_w = np.column_stack([itp(lc_tick, lc_dq[:, w]) for w in WHEELS])
    mea_w = np.column_stack([itp(tick, dqm[:, w]) for w in WHEELS])
    tau_w = np.column_stack([itp(tick, taum[:, w]) for w in WHEELS])
    g = np.column_stack([itp(tick, gyro[:, i]) for i in range(3)])
    kd_w = np.column_stack([itp(lc_tick, lc_kd[:, w]) for w in WHEELS])
    print(f"    common {len(grid)} ms samples; kd in walk = {np.round(np.median(kd_w[kd_w[:,0]>0.05],axis=0),2)}")
    # 只看 kd 稳定在行走值、且轮子在转的样本
    moving = np.abs(mea_w).max(axis=1) > 3.0
    idx = np.where(moving & (np.abs(kd_w[:, 0] - np.median(kd_w[kd_w[:, 0] > 0.05][:, 0])) < 1e-3))[0]
    print(f"    moving samples: {len(idx)} ({100*len(idx)/len(grid):.1f}%)")
    # 连续段取 1024 ms 的窗口做谱
    f, _ = welch(np.zeros(1024), 1000.0, 1024)
    psd_tau = []; psd_dq = []; psd_gyro = []
    for start in range(0, len(grid) - 1024, 256):
        seg = np.arange(start, start + 1024)
        if not np.all(moving[seg]):
            continue
        for ch in range(4):
            _, p = welch(tau_w[seg, ch], 1000.0, 1024); psd_tau.append(p)
            _, p = welch(mea_w[seg, ch], 1000.0, 1024); psd_dq.append(p)
        for ch in range(3):
            _, p = welch(g[seg, ch], 1000.0, 1024); psd_gyro.append(p)
    P_tau = np.mean(psd_tau, axis=0); P_dq = np.mean(psd_dq, axis=0); P_g = np.mean(psd_gyro, axis=0)
    print(f"    windows used={len(psd_tau)//4}")
    # 频带能量
    def band(P, f, lo, hi):
        m = (f >= lo) & (f < hi)
        return np.sqrt(np.trapz(P[m], f[m]))
    bands = [(0.5, 2), (2, 5), (5, 10), (10, 20), (20, 40), (40, 80), (80, 160), (160, 400)]
    print("    band  " + "  ".join(f"{lo}-{hi}Hz" for lo, hi in bands))
    print("    tau   " + "  ".join(f"{band(P_tau,f,lo,hi):8.3f}" for lo, hi in bands))
    print("    wdq   " + "  ".join(f"{band(P_dq,f,lo,hi):8.3f}" for lo, hi in bands))
    print("    gyro  " + "  ".join(f"{band(P_g,f,lo,hi):8.4f}" for lo, hi in bands))
    # 主峰
    for lab, P in (("tau", P_tau), ("wdq", P_dq), ("gyro", P_g)):
        m = f > 2
        pk = f[m][np.argmax(P[m])]
        print(f"    {lab} peak freq (f>2Hz) = {pk:.1f} Hz, PSDmax={P[m].max():.4g}")
    # 时延：指令 -> 实测轮速
    lag, cc = xcorr_lag(cmd_w[:, 0], mea_w[:, 0], 60)
    print(f"    xcorr cmd->dq peak lag = {lag[np.argmax(cc)]} ms (corr {cc.max():.3f}); "
          f"lag0..30 = {np.round(cc[:31],2)}")
    np.savez_compressed(os.path.join(HERE, f"align_{name}.npz"), grid=grid, cmd_w=cmd_w, mea_w=mea_w,
                        tau_w=tau_w, gyro=g, kd_w=kd_w, f=f, P_tau=P_tau, P_dq=P_dq, P_g=P_g)
