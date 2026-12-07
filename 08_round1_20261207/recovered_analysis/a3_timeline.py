# -*- coding: utf-8 -*-
"""A3: 可见时间轴（每 5 s 一格）：命令、轮速、轮力矩、IMU 角速度 —— 用于挑选可比窗口。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for n in ["kd2.0", "kd0.5", "kd1.0"]:
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    pol_mono = d["pol_mono"]; cmd = d["pol_cmd"]
    el = d["el"]; dq = d["dq"]; tau = d["tau"]; gyro = d["gyro"]; quat = d["quat"]
    t_pol = (pol_mono - pol_mono[0]) / 1e9
    t_low = (d["lc_mono"] - pol_mono[0]) / 1e9 if "lc_mono" in d else None
    # low_capture 的时间轴：用 elapsed，把它对齐到 policy 起点 —— 两者都从会话开始计时
    t_cap = el / 1000.0
    print(f"\n===== {n}   (policy {t_pol[0]:.1f}..{t_pol[-1]:.1f}s, capture {t_cap[0]:.1f}..{t_cap[-1]:.1f}s)")
    print("  t[s]   |cmd|      vx      vy      wz  |  wdq_mean wdq_std  tau_rms tau_max|d|  gyro_rms")
    for t0 in np.arange(0, 62, 4):
        m = (t_pol >= t0) & (t_pol < t0 + 4)
        mc = (t_cap >= t0) & (t_cap < t0 + 4)
        if not m.any():
            continue
        c = cmd[m]
        wdq = dq[mc][:, 12:16]; wtau = tau[mc][:, 12:16]
        g = gyro[mc]
        dtau = np.diff(wtau, axis=0)
        print(f"  {t0:5.1f}  {np.linalg.norm(c,axis=1).mean():5.2f}  {c[:,0].mean():6.2f}  {c[:,1].mean():6.2f}  {c[:,2].mean():6.2f} "
              f"|  {wdq.mean():7.2f} {wdq.std():7.2f}  {np.sqrt((wtau**2).mean()):6.2f} {np.abs(wtau).max():6.2f} "
              f"{np.abs(dtau).mean():6.3f}  {np.sqrt((g**2).sum(axis=1).mean()):6.3f}")
