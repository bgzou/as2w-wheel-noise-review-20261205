# -*- coding: utf-8 -*-
# A11: prove the excitation is the 20 ms staircase.
# In each session (kd fixed), in 0.5 s windows compute x = mean |dcmd| per policy step and
# y = wheel torque HF(>40 Hz) RMS. If y ~ propto x with slope ~ kd, each 20 ms step becomes a
# torque impulse that the loop cannot decay before the next step.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd0.5", "20261203-180622_lowjit15b", 0.5),
        ("kd1.0", "20261203-183041_lowjit15b", 1.0)]
ROOT = r"D:\AS2W杩愭帶\AS2-W_CPRO_V3_Simple\浜や粯鍖匼1203_鍥涜冻骞冲湴琛岃蛋lowjit15b\鍚姩鑴氭湰宸ョ▼\logs\field_sessions"


def read_cmd(path):
    tk = []; d = []; k = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            r = np.zeros(16); rk = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                r[int(p[o])] = float(p[o + 3]); rk[int(p[o])] = float(p[o + 5])
            tk.append(int(p[2])); d.append(r); k.append(rk)
    return np.array(tk), np.array(d), np.array(k)


def hf_rms(x, fs=500.0, fc=40.0):
    n = len(x)
    X = np.fft.rfft(x * np.hanning(n))
    f = np.fft.rfftfreq(n, 1 / fs)
    X[f < fc] = 0
    y = np.fft.irfft(X, n)
    return float(np.sqrt(np.mean(y ** 2)))


CH = 13   # contract slot of wheel FR (index 13)
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    tick = d["tick"]; taum = d["tau"]; dqm = d["dq"]
    tk, cmdc, kdc = read_cmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    print(f"\n===== {name} kd={kd}")
    dq1 = cmdc[:, CH]
    chg = np.where(np.abs(np.diff(dq1)) > 1e-12)[0]
    if len(chg) == 0:
        print("   no command changes found"); continue
    print(f"   cmd-change rows={len(chg)}  spacing(tick) median={np.median(np.diff(tk[chg])):.1f}"
          f"  -> {(np.median(np.diff(tk[chg]))/1000):.3f} s")
    dstep = np.abs(np.diff(dq1))[chg]
    kw = kdc[chg, 12]
    walk = kw > kd - 1e-3
    if walk.sum() < 10:
        print("   too few walk steps"); continue
    print(f"   walk steps={int(walk.sum())}  mean |dcmd|/step = {dstep[walk].mean():.3f} rad/s "
          f"(p90 {np.percentile(dstep[walk],90):.3f})")
    rows = []
    for tstart in np.arange(tk[0], tk[-1] - 500, 250):
        w = (tk[chg] >= tstart) & (tk[chg] < tstart + 500)
        if w.sum() < 8 or not np.all(kw[w] > kd - 1e-3):
            continue
        x = dstep[w].mean()
        c = (tick >= tstart) & (tick < tstart + 500)
        if c.sum() < 200:
            continue
        y = np.mean([hf_rms(taum[c, ch]) for ch in range(12, 16)])
        rows.append((x, y))
    rows = np.array(rows)
    if len(rows) < 10:
        print("   too few windows"); continue
    r = np.corrcoef(rows[:, 0], rows[:, 1])[0, 1]
    A = np.column_stack([rows[:, 0], np.ones(len(rows))])
    coef, *_ = np.linalg.lstsq(A, rows[:, 1], rcond=None)
    print(f"   windows={len(rows)}  corr(|dcmd|, HFtau)={r:.2f}   HFtau ~ {coef[0]:.2f}*|dcmd| + {coef[1]:.2f}")
    qs = np.percentile(rows[:, 0], [0, 25, 50, 75, 100])
    for i in range(4):
        m = (rows[:, 0] >= qs[i]) & (rows[:, 0] <= qs[i + 1])
        if m.sum():
            print(f"     |dcmd| {qs[i]:6.3f}-{qs[i+1]:6.3f}: HFtau={rows[m,1].mean():5.3f} Nm  "
                  f"HFtau/(kd*|dcmd|)={rows[m,1].mean()/(kd*rows[m,0].mean()):.2f}")

