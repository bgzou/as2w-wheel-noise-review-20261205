# -*- coding: utf-8 -*-
"""A7: 调试 lowcmd 里轮 dq 指令的实际形状（判断是不是 20ms 阶梯）。"""
import os
import numpy as np
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
for sess in ["20261203-164952_lowjit15b", "20261203-180622_lowjit15b", "20261203-183041_lowjit15b"]:
    mono = []; tk = []; d = []; k = []; st = []
    with open(os.path.join(ROOT, sess, "debug_lowcmd.csv"), "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            r = np.zeros(16); rk = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                r[int(p[o])] = float(p[o + 3]); rk[int(p[o])] = float(p[o + 5])
            mono.append(int(p[1])); tk.append(int(p[2])); d.append(r); k.append(rk); st.append(p[3])
    d = np.array(d); k = np.array(k); mono = np.array(mono); tk = np.array(tk); st = np.array(st)
    print(f"\n== {sess}  rows={len(d)}")
    print("   states:", dict(zip(*np.unique(st, return_counts=True))))
    w = d[:, 12:16]
    print("   wheel dq cmd: min", w.min(axis=0), "max", w.max(axis=0), "std", w.std(axis=0).round(2))
    # 行走段（kd==该会话值）取 200 行看看
    kdw = k[:, 12]
    print("   wheel kd uniq:", np.unique(np.round(kdw, 2))[:8], "... count>0.4:", int((kdw > 0.4).sum()))
    i0 = int(np.argmax(kdw > 0.4 + 1e-6))
    print("   first walk row", i0, " t=", (mono[i0] - mono[0]) / 1e9)
    print("   wheel0 dq cmd rows i0..i0+40:", np.round(w[i0:i0 + 40, 1], 2))
    print("   wheel0 diff>0.3 count:", int((np.abs(np.diff(w[:, 1])) > 0.3).sum()))
