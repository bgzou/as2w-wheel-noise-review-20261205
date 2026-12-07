# -*- coding: utf-8 -*-
# A20: where does the 80-200 Hz torque ripple come from?
#  (a) model prediction: torque caused by the 20 ms target staircase only.
#  (b) is the 80-200 Hz ripple a gear-mesh tone (peak frequency proportional to wheel speed)?
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 500.0


def welch(x, fs=FS, nper=1024):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper]
        acc += np.abs(np.fft.rfft((s - s.mean()) * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


def band(P, f, lo, hi):
    m = (f >= lo) & (f < hi)
    return float(np.sqrt(np.trapezoid(P[m], f[m])))


print("(a) 20ms 阶梯本身能造成多少 80-200 Hz 力矩？（一阶环模型，J=0.01）")
J = 0.010
for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    cmd = z["cmd_w"]; tau = z["tau_w"]; mea = z["mea_w"]
    tau_l = J / kd                                    # 环时间常数
    out = []
    for ch in range(4):
        c = cmd[:, ch]
        # 一阶环对阶梯参考的响应：y[k] = y[k-1] + (1-exp(-dt/tau))*(c[k]-y[k-1])
        a = 1 - np.exp(-0.001 / tau_l)
        y = np.empty_like(c)
        y[0] = c[0]
        for k in range(1, len(c)):
            y[k] = y[k - 1] + a * (c[k] - y[k - 1])
        e_model = c - y
        tau_model = kd * e_model
        mv = np.abs(mea[:, ch]) > 3.0
        if mv.sum() < 4096:
            continue
        f, P = welch(tau_model[mv])
        out.append(band(P, f, 80, 200))
    f, P = welch(tau[(np.abs(mea).max(axis=1) > 3.0), 0])
    print(f"  {n}: 阶梯模型 HF80-200 = {np.mean(out):5.2f} Nm   |   实测 HF80-200 = {band(P, f, 80, 200):5.2f} Nm"
          f"   -> 阶梯只解释 {100*np.mean(out)**2/max(band(P,f,80,200)**2,1e-9):.1f}% 的能量")

print("\n(b) 抖动是不是齿轮啮合音（峰频是否随轮速变化）？")
for n, kd in (("kd2.0", 2.0), ("kd0.5", 0.5)):
    d = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    dq = d["dq"][:, 12:16]; tau = d["tau"][:, 12:16]
    spd = np.abs(dq).max(axis=1)
    print(f"  == {n}")
    for lo, hi in ((3, 6), (6, 9), (9, 12), (12, 18)):
        mv = (spd >= lo) & (spd < hi)
        if mv.sum() < 2048:
            continue
        f, P = welch(tau[mv, 0])
        m = (f >= 40) & (f <= 240)
        pk = f[m][np.argmax(P[m])]
        # 轮速对应的"每转谐波"估算
        rpm = np.median(np.abs(dq[mv, 0])) * 60 / (2 * np.pi)
        print(f"     |dq| {lo:2d}-{hi:2d} rad/s (n={int(mv.sum()):5d}, 中位 {np.median(spd[mv]):5.2f}): "
              f"40-240Hz 峰={pk:6.1f} Hz  强度={P[m].max():.3g}  每转频率={np.median(spd[mv])/(2*np.pi):.2f} Hz")
