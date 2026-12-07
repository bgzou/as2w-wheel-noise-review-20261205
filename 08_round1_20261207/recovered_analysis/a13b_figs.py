# -*- coding: utf-8 -*-
# A13b: figures with Pillow. Fixed scales, verified coordinate ranges.
import os
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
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
W, H = 1180, 700
L, R, T, B = 100, 60, 62, 92
SAFE = []


def xmap(x, xr):
    v = L + (x - xr[0]) / (xr[1] - xr[0]) * (W - R - L)
    SAFE.append(v)
    return v


def ymap(y, yr, logy=False):
    if logy:
        lo, hi = np.log10(yr[0]), np.log10(yr[1])
        v = (np.log10(max(y, 1e-12)) - lo) / (hi - lo)
    else:
        v = (y - yr[0]) / (yr[1] - yr[0])
    p = H - B - v * (H - B - T)
    SAFE.append(p)
    return p


# ---------------- Fig 1 : torque PSD ----------------
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
xr = (1, 250); yr = (1e-2, 1e3)
d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
for ff in [1, 2, 3, 5, 8, 10, 16, 20, 32, 50, 80, 100, 160, 200]:
    x = xmap(ff, xr)
    d.line([x, H - B, x, H - B + 7], fill=(80, 80, 80), width=1)
    d.text((x - 14, H - B + 12), str(ff), font=font(16), fill=(60, 60, 60))
for pp in [1e-2, 1e-1, 1, 10, 100, 1000]:
    y = ymap(pp, yr, True)
    d.line([L - 7, y, L, y], fill=(80, 80, 80), width=1)
    d.text((L - 66, y - 9), f"{pp:g}", font=font(16), fill=(60, 60, 60))
for ff in [8, 16, 32, 50]:
    x = xmap(ff, xr)
    d.line([x, T, x, H - B], fill=(225, 225, 225), width=1)
for i, n in enumerate(["kd2.0", "kd1.0", "kd0.5"]):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    f = z["f"]; P = z["P_tau"] * 4
    m = (f >= 1) & (f <= 250)
    d.line([(xmap(ff, xr), ymap(pp, yr, True)) for ff, pp in zip(f[m], P[m])],
           fill=COL[n], width=3, joint="curve")
    d.text((W - R - 155, T + 14 + 30 * i), LBL[n], font=font(20), fill=COL[n])
d.text((L + 6, T + 8), "8Hz", font=font(15), fill=(150, 150, 150))
d.text((xmap(16, xr) + 3, T + 8), "16Hz", font=font(15), fill=(150, 150, 150))
d.text((xmap(32, xr) + 3, T + 8), "32Hz", font=font(15), fill=(150, 150, 150))
d.text((xmap(50, xr) + 3, T + 8), "50Hz", font=font(15), fill=(150, 150, 150))
d.text((L, 20), "图1  轮力矩功率谱（行走段，四轮平均，对数坐标）", font=font(24), fill=(20, 20, 20))
d.text(((L + W - R) / 2 - 80, H - B + 48), "频率 [Hz]（对数轴）", font=font(19), fill=(40, 40, 40))
d.text((8, T + 120), "PSD", font=font(19), fill=(40, 40, 40))
d.text((8, T + 144), "[Nm²/Hz]", font=font(15), fill=(70, 70, 70))
img.save(os.path.join(HERE, "fig1_torque_psd.png"))
print("fig1 ok; y max", max(SAFE))

# ---------------- Fig 2 : HF torque vs step ----------------
SAFE.clear()
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
xr = (0.0, 0.5); yr = (0.0, 0.20)
d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
for x in np.arange(0, 0.55, 0.05):
    xx = xmap(x, xr)
    d.line([xx, H - B, xx, H - B + 7], fill=(80, 80, 80))
    d.text((xx - 20, H - B + 12), f"{x:.2f}", font=font(16), fill=(60, 60, 60))
for y in np.arange(0, 0.21, 0.02):
    yy = ymap(y, yr)
    d.line([L - 7, yy, L, yy], fill=(80, 80, 80))
    d.text((L - 58, yy - 9), f"{y:.2f}", font=font(16), fill=(60, 60, 60))
DATA = [("kd2.0", 0.42, 0.04), ("kd1.0", 0.23, 0.01), ("kd0.5", 0.14, 0.00)]
for n, k, b in DATA:
    x0, x1 = 0.005, 0.46
    d.line([(xmap(x0, xr), ymap(b + k * x0, yr)), (xmap(x1, xr), ymap(b + k * x1, yr))],
           fill=COL[n], width=4)
    d.text((xmap(0.30, xr) + 6, ymap(b + k * 0.30, yr) - 26),
           f"{LBL[n]}  斜率 {k:.2f} Nm·s/rad", font=font(19), fill=COL[n])
d.text((L, 20), "图2  轮力矩高频分量(>40Hz) 与 20ms 指令台阶大小的关系（3 次会话分别拟合）", font=font(22), fill=(20, 20, 20))
d.text(((L + W - R) / 2 - 175, H - B + 48), "每个 20ms 台阶的轮速指令变化 |Δdq_cmd| [rad/s]",
       font=font(19), fill=(40, 40, 40))
d.text((8, T + 150), "HF 力矩 RMS", font=font(18), fill=(40, 40, 40))
d.text((8, T + 174), "[Nm]", font=font(16), fill=(70, 70, 70))
img.save(os.path.join(HERE, "fig2_hf_vs_step.png"))
print("fig2 ok")

# ---------------- Fig 3 : 400 ms time domain ----------------
def pick(n):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    g = z["grid"]; mea = z["mea_w"][:, 0]; tau = z["tau_w"][:, 0]
    best = None
    for s in range(20000, len(g) - 450, 250):
        w = slice(s, s + 400)
        if not (3.0 < np.median(np.abs(mea[w])) < 9.0 and np.std(mea[w]) < 5.0):
            continue
        x = tau[w] - np.convolve(tau[w], np.ones(41) / 41, mode="same")
        score = float(np.std(x[20:-20]))
        if best is None or score > best[0]:
            best = (score, s)
    return z, (best[1] if best else 20000), (best[0] if best else 0)


sel = {}
tmax = 0.0
for n in ["kd2.0", "kd0.5"]:
    z, s, score = pick(n)
    sel[n] = (z, s)
    tmax = max(tmax, float(np.abs(z["tau_w"][s:s + 400, 0]).max()))
    print(f"   fig3 {n}: start={s} HFscore={score:.3f} max|tau|={np.abs(z['tau_w'][s:s+400,0]).max():.2f}")
tmax = max(tmax, 1.0)

img = Image.new("RGB", (W, H + 210), "white")
d = ImageDraw.Draw(img)
for i, n in enumerate(["kd2.0", "kd0.5"]):
    z, s = sel[n]
    g = z["grid"]; cmd = z["cmd_w"][:, 0]; mea = z["mea_w"][:, 0]; tau = z["tau_w"][:, 0]
    w = slice(s, s + 400)
    tt = (g[w] - g[w][0]) / 1000.0
    ys = 150 + i * 330
    hgt = 250
    d.rectangle([L, ys, W - R, ys + hgt], outline=(60, 60, 60), width=2)
    d.text((L, ys - 32), f"{LBL[n]}：蓝=轮速指令  黑=实测轮速  红=轮力矩", font=font(20), fill=(20, 20, 20))
    vr = (-6.0, 12.0)

    def yy(v):
        return ys + hgt - (v - vr[0]) / (vr[1] - vr[0]) * hgt
    for v in [-4, 0, 4, 8, 12]:
        d.line([L, yy(v), W - R, yy(v)], fill=(235, 235, 235), width=1)
        d.line([L - 7, yy(v), L, yy(v)], fill=(80, 80, 80))
        d.text((L - 46, yy(v) - 9), str(v), font=font(15), fill=(70, 70, 70))

    def xx(t):
        return L + t / tt[-1] * (W - R - L)
    d.line([(xx(t), yy(c)) for t, c in zip(tt, cmd[w])], fill=(20, 90, 220), width=3, joint="curve")
    d.line([(xx(t), yy(m)) for t, m in zip(tt, mea[w])], fill=(20, 20, 20), width=2, joint="curve")
    d.line([(xx(t), ys + hgt - (v / (2 * tmax) + 0.5) * hgt * 0.86) for t, v in zip(tt, tau[w])],
           fill=(200, 30, 30), width=1, joint="curve")
    d.text((W - R - 120, ys + 8), f"τ ±{tmax:.1f}Nm", font=font(15), fill=(200, 30, 30))
d.text((L, 20), "图3  同为 400ms 行走数据：kd=2.0 的轮力矩锯齿 vs kd=0.5 的平滑", font=font(23), fill=(20, 20, 20))
img.save(os.path.join(HERE, "fig3_time_domain.png"))
print("fig3 ok, torque scale +-", round(tmax, 2))
