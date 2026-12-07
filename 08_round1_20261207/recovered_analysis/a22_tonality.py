# -*- coding: utf-8 -*-
# A22: "continuous hum" -> look for NARROW LINES (tonality), not band energy.
#   * wheel torque: is there a comb at 50/100/150/200 Hz (= the 20 ms policy update)?
#   * body gyro: the best available proxy for what is radiated (structure-borne vibration).
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 500.0


def spec(x, nper=1024):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    t = np.arange(nper)
    A = np.column_stack([t - t.mean(), np.ones(nper)])
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper].astype(float)
        coef, *_ = np.linalg.lstsq(A, s, rcond=None)
        s = s - A @ coef
        acc += np.abs(np.fft.rfft(s * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / FS), acc


def lines(f, P, lo=20, hi=250, nshow=10, prom=6.0):
    m = (f >= lo) & (f <= hi)
    ff, pp = f[m], P[m]
    out = []
    for i in range(2, len(pp) - 2):
        if pp[i] > pp[i - 1] and pp[i] > pp[i + 1]:
            loc = np.median(pp[max(0, i - 40):i + 40])
            if loc > 0 and pp[i] / loc > prom:
                out.append((ff[i], pp[i] / loc, np.sqrt(pp[i])))
    out.sort(key=lambda x: -x[1])
    return out[:nshow]


for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    tau = d["tau"][:, 12:16]; gyro = d["gyro"]; dq = d["dq"][:, 12:16]
    mv = np.abs(dq).max(axis=1) > 3.0
    idx = np.where(mv)[0]
    runs = [r for r in np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(r) >= 1024]
    sel = np.concatenate([np.arange(r[0], r[-1] + 1) for r in runs])
    print(f"\n===== {n} kd={kd}  用 {len(sel)} 帧 ({len(runs)} 段, 每段>=2s)")
    # 轮力矩
    P = None
    for ch in range(4):
        f, a = spec(tau[sel, ch]); P = a if P is None else P + a
    P /= 4
    print("  轮力矩 20-250Hz 窄带线（频率 Hz, 峰值/本底, 幅值 rad/s 或 Nm）:")
    for fr, pr, amp in lines(f, P):
        print(f"     {fr:6.1f} Hz   峰/底={pr:6.1f}   幅值={amp:6.4f}")
    # 机身陀螺（三个轴合成模）
    print("  机身陀螺（三轴功率和，单位 (rad/s)^2/Hz）:")
    Pg = None
    for ax in range(3):
        f2, a = spec(np.abs(gyro[sel, ax])); Pg = a if Pg is None else Pg + a
    for fr, pr, amp in lines(f2, Pg):
        print(f"     {fr:6.1f} Hz   峰/底={pr:6.1f}   幅值={amp:6.4f}")
