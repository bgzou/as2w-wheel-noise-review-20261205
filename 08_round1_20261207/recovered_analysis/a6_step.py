# -*- coding: utf-8 -*-
"""A6: 列自检 + 轮速阶跃响应的集合平均（估计纯时延 Td 与时间常数 tau=J/kd）。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd0.5", "20261203-180622_lowjit15b", 0.5),
        ("kd1.0", "20261203-183041_lowjit15b", 1.0)]
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"

for n in ["kd2.0", "kd0.5", "kd1.0"]:
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    ddq = d["ddq"][:, 12:16]
    print(n, "ddq(wheels) absmax", np.round(np.abs(ddq).max(axis=0), 3),
          "p99", np.round(np.percentile(np.abs(ddq), 99, axis=0), 3),
          "nonzero frac", round(float((np.abs(ddq) > 1e-9).mean()), 4))

print()
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    el = d["el"]; tick = d["tick"]; dqm = d["dq"]; taum = d["tau"]
    lc_mono = None
    # 重新读 lowcmd 只取 dq 与 tick
    dq_cmd = []; tk = []
    with open(os.path.join(ROOT, sess, "debug_lowcmd.csv"), "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            r = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                r[int(p[o])] = float(p[o + 3])
            dq_cmd.append(r); tk.append(int(p[2]))
    dq_cmd = np.array(dq_cmd); tk = np.array(tk)
    tk0 = max(tk[0], tick[0]); tk1 = min(tk[-1], tick[-1])
    grid = np.arange(tk0, tk1, 1)
    def itp(tt, vv):
        o = np.argsort(tt); return np.interp(grid, tt[o], vv[o])
    mea = np.column_stack([itp(tick, dqm[:, w]) for w in range(12, 16)])
    tau = np.column_stack([itp(tick, taum[:, w]) for w in range(12, 16)])
    cmd = np.column_stack([itp(tk, dq_cmd[:, w]) for w in range(12, 16)])
    # 找阶跃：cmd 在 1ms 栅格上的跳变（20ms 一次，跳变会持续 1 个样本）
    print(f"===== {name} kd={kd}")
    for ch in [0]:
        dcmd = np.diff(cmd[:, ch])
        jumps = np.where(np.abs(dcmd) > 0.8)[0]
        print(f"   wheel{ch}: {len(jumps)} 个 >0.8 rad/s 的指令跳变; |dcmd| p50={np.median(np.abs(dcmd[np.abs(dcmd)>0.8])):.2f}")
        # 集合平均：跳变时刻前 5ms ~ 后 60ms
        pre, post = 6, 80
        acc = []; nused = 0
        for j in jumps:
            if j < pre + 5 or j + post >= len(grid):
                continue
            step = cmd[j + 1, ch] - cmd[j, ch]
            if abs(step) < 1.0 or abs(step) > 6.0:
                continue
            seg = mea[j - pre:j + post, ch]
            base = mea[j - pre:j, ch].mean()
            acc.append((seg - base) * np.sign(step))
            nused += 1
        if nused < 20:
            print("   too few steps"); continue
        A = np.mean(acc, axis=0)
        tms = (np.arange(len(A)) - pre)  # ms
        print(f"   nsteps={nused}  平均阶跃响应（ms: 值）:")
        for k in range(0, len(A), 4):
            print(f"      {tms[k]:+3d}ms {A[k]:7.3f}")
        # 63% 上升点
        final = A[-10:].mean()
        print(f"   final={final:.3f}; 63%={0.63*final:.3f}")
        idx63 = np.argmax(A >= 0.63 * final) if final > 0 else -1
        print(f"   到达 63% 的时间 = {tms[idx63] if idx63 >= 0 else 'n/a'} ms")
