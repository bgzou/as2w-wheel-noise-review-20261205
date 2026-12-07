# -*- coding: utf-8 -*-
# A24: control experiment for the synchronous average -- average the COMMAND and the MEASURED
# wheel speed at the same instants. This tells us (a) the alignment pipeline works, (b) what the
# real step response of the wheel loop looks like (no model, no assumption about J).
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
    tick = d["tick"]; dq = d["dq"][:, 12:16]; tau = d["tau"][:, 12:16]
    tk, cmdc = read_cmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    diff = np.abs(np.diff(cmdc[:, 13]))
    idx = np.where(diff > 1e-12)[0] + 1
    chg = tk[idx]; step = diff[idx - 1]
    ok = (step > 0.4) & (step < 1.5)
    acc_c = [[] for _ in range(4)]; acc_m = [[] for _ in range(4)]; acc_t = [[] for _ in range(4)]
    used = 0
    for k, t in enumerate(chg):
        if not ok[k]:
            continue
        i = int(np.searchsorted(tick, t))
        if i < 2 or i + 60 >= len(tick):
            continue
        if np.abs(dq[i]).max() < 3.0:
            continue
        sgn = np.sign(cmdc[idx[k], 13] - cmdc[idx[k] - 1, 13])
        for c in range(4):
            acc_c[c].append((cmdc[i:i + 50, 12 + c] - cmdc[i - 1, 12 + c]) * sgn)
            acc_m[c].append((dq[i:i + 50, c] - dq[i - 1, c]) * sgn)
            acc_t[c].append((tau[i:i + 50, c] - tau[i - 1, c]) * sgn)
        used += 1
    print(f"\n===== {n} kd={kd}  events={used}")
    if used < 30:
        print("   too few"); continue
    C = np.mean(np.array(acc_c), axis=(0, 1))
    M = np.mean(np.array(acc_m), axis=(0, 1))
    T = np.mean(np.array(acc_t), axis=(0, 1))
    print("   ms :   Δ指令      Δ实测轮速     Δ力矩")
    for ms in list(range(0, 13)) + [16, 20, 24, 28]:
        print(f"   {ms:3d}: {C[ms]:+8.3f}   {M[ms]:+8.3f}    {T[ms]:+7.3f}")
    # 由实测轮速的上升拟合时间常数（取 0..30ms，用 63% 点）
    fin = M[25:40].mean()
    if abs(fin) > 0.05:
        i63 = int(np.argmax(np.abs(M[:45]) >= 0.63 * abs(fin)))
        print(f"   终值≈{fin:+.3f} rad/s, 63% 到达时间 ≈ {i63} ms")
