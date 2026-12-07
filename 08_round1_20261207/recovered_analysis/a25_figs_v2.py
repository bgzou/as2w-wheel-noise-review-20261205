# -*- coding: utf-8 -*-
# A25: rebuild the report figures on ONE consistent basis, matching the CURRENT conclusion.
#   fig1: wheel-torque PSD, 3 kd (unchanged idea, regenerated)
#   fig2: 80-200 Hz torque RMS vs kd  +  how much of it the 20 ms staircase can explain
#   fig3: 80-200 Hz band-passed torque, same 400 ms scale, kd=2.0 vs kd=0.5
import os
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd1.0", "20261203-183041_lowjit15b", 1.0),
        ("kd0.5", "20261203-180622_lowjit15b", 0.5)]
FONT = r"C:\Windows\Fonts\msyh.ttc"
if not os.path.exists(FONT):
    FONT = r"C:\Windows\Fonts\simsun.ttc"
_fc = {}


def font(sz):
    if sz not in _fc:
        try:
            _fc[sz] = ImageFont.truetype(FONT, sz)
        except Exception:
            _fc[sz] = ImageFont.load_default()
    return _fc[sz]


COL = {"kd2.0": (200, 30, 30), "kd1.0": (20, 90, 200), "kd0.5": (10, 140, 60)}
LBL = {"kd2.0": "kd = 2.0", "kd1.0": "kd = 1.0", "kd0.5": "kd = 0.5"}
J = 0.010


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


def spec(x, fs=500.0, nper=1024):
    w = np.hanning(nper); step = nper // 2
    n = (len(x) - nper) // step + 1
    t = np.arange(nper)
    A = np.column_stack([t - t.mean(), np.ones(nper)])
    acc = np.zeros(nper // 2 + 1)
    for i in range(n):
        s = x[i * step:i * step + nper].astype(float)
        c, *_ = np.linalg.lstsq(A, s, rcond=None)
        acc += np.abs(np.fft.rfft((s - A @ c) * w)) ** 2
    acc /= (n * (w ** 2).sum())
    return np.fft.rfftfreq(nper, 1 / fs), acc


def band(P, f, lo, hi):
    m = (f >= lo) & (f < hi)
    return float(np.sqrt(np.trapezoid(P[m], f[m])))


def bp(x, fs=500.0, lo=80, hi=200):
    n = len(x)
    X = np.fft.rfft(x * np.hanning(n))
    f = np.fft.rfftfreq(n, 1 / fs)
    X[(f < lo) | (f > hi)] = 0
    return np.fft.irfft(X, n)


# ---------- 统一口径：同一批连续窗口，实测 vs "阶梯可解释" ----------
res = {}
for n, sess, kd in SESS:
    c = np.load(os.path.join(HERE, f"cache_{n}.npz"))
    tick = c["tick"]; tau = c["tau"][:, 12:16]; dqm = c["dq"][:, 12:16]
    tk, cmdc = read_cmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    mv = np.abs(dqm).max(axis=1) > 3.0
    idx = np.where(mv)[0]
    runs = [r for r in np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(r) >= 1024]
    meas, mod, model_td = [], [], []
    tau_l = J / kd
    a = 1 - np.exp(-0.002 / tau_l)
    for r in runs:
        s = slice(r[0], r[-1] + 1)
        tk_run = tick[s]
        # ZOH：每帧取 lowstate_tick <= 该帧 tick 的最新指令
        j = np.searchsorted(tk, tk_run, side="right") - 1
        j = np.clip(j, 0, len(tk) - 1)
        for ch in range(4):
            cmd = cmdc[j, 12 + ch]
            y = np.empty_like(cmd)
            y[0] = cmd[0]
            for k in range(1, len(cmd)):
                y[k] = y[k - 1] + a * (cmd[k] - y[k - 1])
            m_tau = kd * (cmd - y)
            f, P = spec(tau[s, ch]); meas.append(band(P, f, 80, 200))
            f, P = spec(m_tau); mod.append(band(P, f, 80, 200))
            model_td.append(np.std(m_tau))
    res[n] = (np.mean(meas), np.mean(mod), kd)
    print(f"{n} kd={kd}: 实测 HF80-200 = {np.mean(meas):.3f} Nm ; 阶梯模型 = {np.mean(mod):.3f} Nm "
          f"-> 阶梯占能量 {100*np.mean(mod)**2/np.mean(meas)**2:.0f}%")

# ---------- fig 2: 分组柱状 ----------
W, H = 1120, 700
L, R, T, B = 105, 60, 96, 110
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
ymax = 4.6


def yy(v):
    return H - B - v / ymax * (H - B - T)


for v in np.arange(0, 4.8, 0.5):
    y = yy(v)
    d.line([L, y, W - R, y], fill=(238, 238, 238), width=1)
    d.line([L - 7, y, L, y], fill=(80, 80, 80))
    d.text((L - 58, y - 9), f"{v:.1f}", font=font(16), fill=(60, 60, 60))
bw = 62
xs = []
for i, n in enumerate(["kd2.0", "kd1.0", "kd0.5"]):
    cx = L + (W - R - L) * (i + 0.5) / 3
    xs.append(cx)
    m, mo, kd = res[n]
    for j, (val, col, lab) in enumerate([(m, COL[n], "实测"), (mo, (170, 170, 170), "阶梯可解释")]):
        x0 = cx - bw - 6 if j == 0 else cx + 6
        d.rectangle([x0, yy(val), x0 + bw, H - B], fill=col, outline=(40, 40, 40))
        d.text((x0 + 6, yy(val) - 26), f"{val:.2f}", font=font(18), fill=(20, 20, 20))
    d.text((cx - 34, H - B + 8), LBL[n], font=font(20), fill=(20, 20, 20))
    d.text((cx - 40, H - B + 34), f"(kd={kd:g})", font=font(15), fill=(90, 90, 90))
d.text((L, 20), "图2  轮力矩 80–200 Hz 分量：实测值 vs 20 ms 阶梯能解释的部分", font=font(23), fill=(20, 20, 20))
d.text((L, 56), "灰色 = 由指令驱动的一阶环模型预测；差值 = kd 放大的轮系自身速度微振", font=font(17), fill=(70, 70, 70))
d.text((W - R - 250, T + 12), "■ 实测   ■ 阶梯可解释", font=font(17), fill=(90, 90, 90))
d.text((6, T + 200), "RMS [Nm]", font=font(17), fill=(40, 40, 40))
img.save(os.path.join(HERE, "fig2_hf_vs_step.png"))
print("fig2 ok")

# ---------- fig 3: 80-200Hz 带通对比 ----------
z2 = np.load(os.path.join(HERE, "align_kd2.0.npz"))
z5 = np.load(os.path.join(HERE, "align_kd0.5.npz"))
panels = []
for z, n in ((z2, "kd2.0"), (z5, "kd0.5")):
    tau = z["tau_w"][:, 0]; mea = z["mea_w"][:, 0]
    best = None
    for s in range(20000, len(tau) - 500, 250):
        if not (3.0 < np.median(np.abs(mea[s:s + 400])) < 9.0):
            continue
        h = bp(tau[s:s + 400])
        sc = float(np.std(h))
        if best is None or sc > best[0]:
            best = (sc, s, h)
    panels.append((n, best[2]))
amp = max(np.abs(p[1]).max() for p in panels)
H2 = 330
img = Image.new("RGB", (W, H2 * 2 + 120), "white")
d = ImageDraw.Draw(img)
d.text((L, 18), "图3  80–200 Hz 带通后的轮力矩（400 ms，同一纵轴）：kd=2.0 的嗡鸣分量比 kd=0.5 大数倍",
       font=font(22), fill=(20, 20, 20))
for i, (n, h) in enumerate(panels):
    ys = 80 + i * H2
    hgt = 220
    d.rectangle([L, ys, W - R, ys + hgt], outline=(60, 60, 60), width=2)
    d.text((L, ys - 28), LBL[n], font=font(20), fill=COL[n])
    d.text((W - R - 150, ys - 28), f"±{amp:.2f} Nm", font=font(16), fill=(90, 90, 90))
    d.line([L, ys + hgt / 2, W - R, ys + hgt / 2], fill=(225, 225, 225), width=1)
    px = [(L + k / len(h) * (W - R - L), ys + hgt / 2 - v / amp * hgt / 2 * 0.9) for k, v in enumerate(h)]
    d.line(px, fill=COL[n], width=2, joint="curve")
img.save(os.path.join(HERE, "fig3_time_domain.png"))
print("fig3 ok; amp=±%.2f Nm" % amp, "std:", [round(float(np.std(p[1])), 2) for p in panels])
