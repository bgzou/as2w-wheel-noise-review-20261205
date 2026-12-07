# -*- coding: utf-8 -*-
"""A2: 按状态/时间段切分，核对轮 kd 实际值、行走窗口、轮速与轮力矩的统计。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = ["kd2.0", "kd0.5", "kd1.0"]

def load_npz(n):
    return np.load(os.path.join(HERE, f"cache_{n}.npz"))

for n in SESS:
    d = load_npz(n)
    lc_mono = d["lc_mono"]; lc_tick = d["lc_tick"]; lc_dq = d["lc_dq"]; lc_kd = d["lc_kd"]; lc_q = d["lc_q"]
    pol_mono = d["pol_mono"]; pol_cmd = d["pol_cmd"]
    el = d["el"]; tick = d["tick"]; dq = d["dq"]; tau = d["tau"]
    print(f"===== {n}")
    kd_w = lc_kd[:, 12:16]
    u, c = np.unique(np.round(kd_w, 3), return_counts=True)
    print("   wheel kd histogram:", {float(a): int(b) for a, b in zip(u, c)})
    # 只用行走段（policy |cmd|>0.1 的连续段）看看 kd
    t_pol = (pol_mono - pol_mono[0]) / 1e9
    cmdn = np.linalg.norm(pol_cmd, axis=1)
    walk = cmdn > 0.10
    print(f"   walk fraction={walk.mean():.2f}  t range={t_pol[walk][0]:.1f}..{t_pol[walk][-1]:.1f}s")
    # lowcmd kd in walk windows
    t_lc = (lc_mono - pol_mono[0]) / 1e9
    idx = np.searchsorted(t_pol, t_lc).clip(0, len(t_pol) - 1)
    w_lc = walk[idx]
    kw = lc_kd[w_lc, 12:16]
    print(f"   wheel kd during walk: mean={kw.mean(axis=0).round(3)} std={kw.std(axis=0).round(4)}")
    lg = lc_kd[w_lc, 0:12]
    print(f"   leg kd during walk: unique={np.unique(np.round(lg,3))[:6]} kp_like...")
    # 轮速/轮力矩统计（低通 5Hz 后 + 原始）
    print(f"   measured wheel dq: p50={np.percentile(dq[:,12:16],50,axis=0).round(2)} "
          f"p99={np.percentile(dq[:,12:16],99,axis=0).round(2)} min={dq[:,12:16].min(axis=0).round(2)} max={dq[:,12:16].max(axis=0).round(2)}")
    print(f"   measured wheel tau: p50={np.percentile(tau[:,12:16],50,axis=0).round(2)} "
          f"p99={np.percentile(tau[:,12:16],99,axis=0).round(2)} min={tau[:,12:16].min(axis=0).round(2)} max={tau[:,12:16].max(axis=0).round(2)}")
    print(f"   measured leg tau |.| p99={np.percentile(np.abs(tau[:,0:12]),99).round(2)}")
    # 高频能量占比：一阶差分能量 / 总量
    for lab, sig in (("wheel_dq", dq[:, 12:16]), ("wheel_tau", tau[:, 12:16])):
        dif = np.diff(sig, axis=0)
        print(f"   {lab}: std={sig.std(axis=0).round(3)}  std(diff)={dif.std(axis=0).round(3)} "
              f"ratio={100*(dif.std(axis=0)/sig.std(axis=0)).round(1)}%")
