# -*- coding: utf-8 -*-
# A18: decisive test -- is the kd=2.0 wheel loop SELF-OSCILLATING (unstable) or just
# amplifying a staircase?  Look at the velocity error e = dq_cmd - dq_meas.
#   * self-oscillation  -> high-frequency content of e grows with kd (loop is the source)
#   * pure gain/high-pass -> e is essentially the same across kd (only tau = J/kd changes how
#     fast e decays), and torque = kd*e explains everything.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def welch(x, fs=1000.0, nper=1024):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper]
        acc += np.abs(np.fft.rfft((s - s.mean()) * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


print("e = dq_cmd - dq_meas   (1 ms grid, 只用轮在转的窗口)")
print(f"{'sess':6s} {'kd':>4s} {'|e|rms':>8s} {'e 5-20':>8s} {'e 20-80':>8s} {'e 80-200':>9s} {'e 200-400':>10s} {'tau_rms':>8s} {'tau80-200':>10s}")
for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    cmd = z["cmd_w"]; mea = z["mea_w"]; tau = z["tau_w"]
    e = cmd - mea
    mv = np.abs(mea).max(axis=1) > 3.0
    bands = {b: [] for b in ("5-20", "20-80", "80-200", "200-400")}
    tb = []
    for ch in range(4):
        x = e[mv, ch]
        if len(x) < 4096:
            continue
        f, P = welch(x)
        for b in bands:
            lo, hi = map(float, b.split("-"))
            m = (f >= lo) & (f < hi)
            bands[b].append(np.sqrt(np.trapezoid(P[m], f[m])))
        tt = tau[mv, ch]
        f2, P2 = welch(tt)
        m = (f2 >= 80) & (f2 < 200)
        tb.append(np.sqrt(np.trapezoid(P2[m], f2[m])))
    er = float(np.sqrt(np.mean(e[mv] ** 2)))
    print(f"{n:6s} {kd:4.1f} {er:8.3f} {np.mean(bands['5-20']):8.3f} {np.mean(bands['20-80']):8.3f} "
          f"{np.mean(bands['80-200']):9.3f} {np.mean(bands['200-400']):10.3f} "
          f"{float(np.sqrt(np.mean(tau[mv]**2))):8.3f} {np.mean(tb):10.3f}")

print("\n归一化：e 的高频 / 每步台阶大小（消除操纵输入差异）")
STEP = {"kd2.0": 0.146, "kd1.0": 0.194, "kd0.5": 0.200}
for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    mea = z["mea_w"]; e = z["cmd_w"] - z["mea_w"]
    mv = np.abs(mea).max(axis=1) > 3.0
    f, P = welch(e[mv, 0])
    m = (f >= 80) & (f < 200)
    hf = float(np.sqrt(np.trapezoid(P[m], f[m])))
    print(f"  {n}: e(80-200Hz)={hf:.3f} rad/s  /step={hf/STEP[n]:.2f} /(kd*step)={hf/(kd*STEP[n]):.2f}")
