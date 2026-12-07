# -*- coding: utf-8 -*-
# A23: cycle-synchronous average locked to the 20 ms policy update.
# A jittering impulse train (20.0-25.6 ms) smears a PSD line, so PSD prominence UNDERSTATES it.
# Folding the torque/gyro at the update instants recovers the phase-locked part.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd1.0", "20261203-183041_lowjit15b", 1.0),
        ("kd0.5", "20261203-180622_lowjit15b", 0.5)]


def read_cmd(path):
    tk = []; d = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            r = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                r[int(p[o])] = float(p[o + 3])
            tk.append(int(p[2])); d.append(r)
    return np.array(tk), np.array(d)


for n, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    tick = d["tick"]; tau = d["tau"]; gyro = d["gyro"]; dq = d["dq"]
    tk, cmdc = read_cmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    # 更新时刻：轮 13 的指令发生变化
    chg = tk[np.where(np.abs(np.diff(cmdc[:, 13])) > 1e-12)[0] + 1]
    step = np.abs(np.diff(cmdc[:, 13]))
    step = step[np.where(np.abs(np.diff(cmdc[:, 13])) > 1e-12)[0]]
    ok = (step > 0.2) & (step < 2.0)
    t0 = tick[0]
    acc_t = [[] for _ in range(4)]
    acc_g = [[] for _ in range(3)]
    used = 0
    for k, t in enumerate(chg):
        if k >= len(step) or not ok[k]:
            continue
        i = int(np.searchsorted(tick, t))
        if i < 1 or i + 60 >= len(tick):
            continue
        if np.abs(dq[i, 12:16]).max() < 3.0:      # 轮子要在转
            continue
        base = tau[i - 1, 12:16]
        for c in range(4):
            acc_t[c].append(tau[i:i + 50, 12 + c] - base[c])
        gb = gyro[i - 1]
        for ax in range(3):
            acc_g[ax].append(gyro[i:i + 50, ax] - gb[ax])
        used += 1
    print(f"\n===== {n} kd={kd}  同步平均事件数={used}（每步 0.2-2.0 rad/s、轮在转）")
    if used < 20:
        print("   too few events"); continue
    A = np.mean(np.array(acc_t), axis=(0, 1))
    G = np.mean(np.array(acc_g), axis=(0, 1))
    print("   平均轮力矩增量（ms: Nm，四轮平均）:")
    print("     " + "  ".join(f"{ms:2d}:{A[ms]:+.3f}" for ms in range(0, 41, 4)))
    print(f"   0-10ms 均幅 {A[0:11].mean():+.3f} Nm, 峰值 {A[0:20].max():+.3f} / 谷值 {A[0:20].min():+.3f}")
    print("   平均机身角速度增量（ms: rad/s，三轴平均）:")
    print("     " + "  ".join(f"{ms:2d}:{G[ms]:+.5f}" for ms in range(0, 41, 4)))
