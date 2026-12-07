# -*- coding: utf-8 -*-
# A19: the decisive experiment for "would smoothing the target fix kd=2.0?"
# Find segments where the wheel target is EXACTLY constant for >=120 ms (the perfect-smoothing
# limit) while the wheel is turning. Compare the HF torque there against the whole walking set.
# If the HF torque persists with a constant target -> the staircase is NOT the source and
# smoothing the target will not fix it. (Alignment-free: only uses the torque signal.)
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def welch(x, fs=1000.0, nper=512):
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


for n, kd in (("kd2.0", 2.0), ("kd1.0", 1.0), ("kd0.5", 0.5)):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    cmd = z["cmd_w"]; mea = z["mea_w"]; tau = z["tau_w"]
    print(f"\n===== {n} kd={kd}")
    for ch in range(4):
        c = cmd[:, ch]; m = mea[:, ch]; t = tau[:, ch]
        # 平坦段：连续 >=120 ms 指令不变，且轮子在转
        flat = np.zeros(len(c), bool)
        i = 0
        while i < len(c):
            j = i
            while j + 1 < len(c) and abs(c[j + 1] - c[i]) < 1e-9:
                j += 1
            if j - i >= 120:
                flat[i:j + 1] = True
            i = j + 1
        mov = np.abs(m) > 3.0
        sel_flat = flat & mov
        f_all = mov
        if sel_flat.sum() < 600:
            print(f"  wheel{ch}: flat segments only {int(sel_flat.sum())} ms (too few)")
            continue
        # 取连续块拼起来做谱（块长 >=512 ms）
        idx = np.where(sel_flat)[0]
        segs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
        segs = [s for s in segs if len(s) >= 512]
        if not segs:
            print(f"  wheel{ch}: no long flat block (max {max(len(s) for s in segs) if segs else 0} ms)")
            continue
        Pflat = None
        for s in segs:
            f, P = welch(t[s])
            Pflat = P if Pflat is None else Pflat + P
        Pflat /= len(segs)
        f, Pall = welch(t[sel_flat])
        print(f"  wheel{ch}: flat {int(sel_flat.sum())} ms in {len(segs)} blocks, "
              f"|dq|mean={np.abs(m[sel_flat]).mean():5.2f}  HF80-200: flat={band(Pflat,f,80,200):5.2f} Nm")
    # 对照：全部行走段
    f, P = welch(tau[mov_mask := (np.abs(mea).max(axis=1) > 3.0), 0])
    print(f"  参考：全部行走段 wheel0 HF80-200 = {band(P, f, 80, 200):5.2f} Nm, "
          f"|dq|mean={np.abs(mea[mov_mask,0]).mean():5.2f}")
