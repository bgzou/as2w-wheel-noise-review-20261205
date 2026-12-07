# -*- coding: utf-8 -*-
# A13: make PNG figures with Pillow (no matplotlib available).
import os
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = HERE
FONT = r"C:\Windows\Fonts\msyh.ttc"
if not os.path.exists(FONT):
    FONT = r"C:\Windows\Fonts\simsun.ttc"


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


COL = {"kd2.0": (200, 30, 30), "kd1.0": (20, 90, 200), "kd0.5": (10, 140, 60)}
LBL = {"kd2.0": "kd = 2.0", "kd1.0": "kd = 1.0", "kd0.5": "kd = 0.5"}
W, H = 1180, 720
L, R, T, B = 95, 60, 60, 90


def axes(d, title, xlab, ylab, xr, yr, logy=False):
    d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
    d.text((L, 22), title, font=font(24), fill=(20, 20, 20))
    d.text(((L + W - R) / 2 - 40, H - B + 52), xlab, font=font(20), fill=(40, 40, 40))
    # y label rotated: draw on a temp image
    tmp = Image.new("RGBA", (300, 40), (255, 255, 255, 0))
    td = ImageDraw.Draw(tmp)
    td.text((5, 5), ylab, font=font(20), fill=(40, 40, 40))
    tmp = tmp.rotate(90, expand=True)
    return tmp


def xmap(x, xr):
    return L + (x - xr[0]) / (xr[1] - xr[0]) * (W - R - L)


def ymap(y, yr, logy):
    if logy:
        lo, hi = np.log10(yr[0]), np.log10(yr[1])
        v = (np.log10(max(y, 1e-12)) - lo) / (hi - lo)
    else:
        v = (y - yr[0]) / (yr[1] - yr[0])
    return H - B - v * (H - B - T)


# ---------- Fig 1: torque PSD ----------
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
f = None
for n in ["kd2.0", "kd1.0", "kd0.5"]:
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    f = z["f"]; P = z["P_tau"] * 4.0   # x4 = sum of 4 wheels, arbitrary scale
    m = (f >= 1) & (f <= 250)
    px = [(xmap(ff, (1, 250)), ymap(pp, (1e-3, 1e2), True)) for ff, pp in zip(f[m], P[m])]
    d.line(px, fill=COL[n], width=3, joint="curve")
    d.text((W - R - 150, T + 20 + 30 * ["kd2.0", "kd1.0", "kd0.5"].index(n)),
           LBL[n], font=font(20), fill=COL[n])
# grid 1..250
for ff in [1, 2, 3, 5, 8, 10, 16, 20, 32, 50, 80, 100, 160, 200]:
    x = xmap(ff, (1, 250))
    d.line([x, H - B, x, H - B + 7], fill=(80, 80, 80), width=1)
    d.text((x - 14, H - B + 12), str(ff), font=font(16), fill=(60, 60, 60))
for pp in [1e-2, 1e-1, 1, 10, 100]:
    y = ymap(pp, (1e-3, 1e2), True)
    d.line([L - 7, y, L, y], fill=(80, 80, 80), width=1)
    d.text((L - 62, y - 9), f"{pp:g}", font=font(16), fill=(60, 60, 60))
d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
d.text((L, 24), "轮力矩功率谱 (行走段)", font=font(24), fill=(20, 20, 20))
d.text((W - 330, 24), "红 kd2.0 / 蓝 kd1.0 / 绿 kd0.5", font=font(18), fill=(90, 90, 90))
d.text(((L + W - R) / 2 - 70, H - B + 46), "频率 f [Hz] (对数轴)", font=font(20), fill=(40, 40, 40))
d.text((6, T + 150), "PSD", font=font(20), fill=(40, 40, 40))
d.text((6, T + 176), "[Nm²/Hz]", font=font(16), fill=(70, 70, 70))
# annotate peaks
for ff, tx in [(8, "kd0.5 环极点 ~8Hz"), (16, "kd1.0 ~16Hz"), (32, "kd2.0 ~32Hz"), (50, "50Hz = 20ms 阶梯")]:
    x = xmap(ff, (1, 250))
    d.line([x, T + 40, x, H - B], fill=(180, 180, 180), width=1)
img.save(os.path.join(OUT, "fig1_torque_psd.png"))
print("fig1 ok")

# ---------- Fig 2: HF torque vs per-step command change ----------
DATA = {"kd2.0": (0.146, 0.42, 0.04, 0.57, 2.0), "kd1.0": (0.194, 0.23, 0.01, 0.80, 1.0),
        "kd0.5": (0.200, 0.14, 0.00, 0.85, 0.5)}
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
xr = (0.0, 0.5); yr = (0.0, 0.20)
for n, (xm, k, b, r, kd) in DATA.items():
    x0, x1 = 0.005, 0.46
    px = [(xmap(x0, xr), ymap(b + k * x0, yr, False)), (xmap(x1, xr), ymap(b + k * x1, yr, False))]
    d.line(px, fill=COL[n], width=4)
    d.text((xmap(x1, xr) - 150, ymap(b + k * x1, yr, False) - 28), f"{LBL[n]}  (斜率 {k:.2f})",
           font=font(20), fill=COL[n])
d.rectangle([L, T, W - R, H - B], outline=(60, 60, 60), width=2)
for x in np.arange(0, 0.55, 0.05):
    xx = xmap(x, xr); d.line([xx, H - B, xx, H - B + 7], fill=(80, 80, 80))
    d.text((xx - 20, H - B + 12), f"{x:.2f}", font=font(16), fill=(60, 60, 60))
for y in np.arange(0, 0.21, 0.02):
    yy = ymap(y, yr, False); d.line([L - 7, yy, L, yy], fill=(80, 80, 80))
    d.text((L - 58, yy - 9), f"{y:.2f}", font=font(16), fill=(60, 60, 60))
d.text((L, 24), "轮力矩高频分量(>40Hz) 对 20ms 指令台阶大小的依赖", font=font(24), fill=(20, 20, 20))
d.text(((L + W - R) / 2 - 150, H - B + 50), "每个 20ms 台阶的轮速指令变化 |Δdq_cmd| [rad/s]",
       font=font(20), fill=(40, 40, 40))
d.text((6, T + 170), "HF 力矩", font=font(20), fill=(40, 40, 40))
d.text((6, T + 196), "RMS [Nm]", font=font(18), fill=(70, 70, 70))
img.save(os.path.join(OUT, "fig2_hf_vs_step.png"))
print("fig2 ok")

# ---------- Fig 3: 300 ms time domain ----------
img = Image.new("RGB", (W, H + 200), "white")
d = ImageDraw.Draw(img)
for i, n in enumerate(["kd2.0", "kd0.5"]):
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    g = z["grid"]; cmd = z["cmd_w"][:, 0]; mea = z["mea_w"][:, 0]; tau = z["tau_w"][:, 0]
    # 找一段: 轮速 5..9 rad/s、稳态的 300ms
    t0 = None
    for s in range(20000, len(g) - 400, 500):
        w = slice(s, s + 300)
        if 4.0 < np.median(np.abs(mea[w])) < 9.0 and np.std(mea[w]) < 4.0:
            t0 = s; break
    if t0 is None:
        t0 = 20000
    w = slice(t0, t0 + 300)
    tt = (g[w] - g[w][0]) / 1000.0
    ys = 150 + i * 320
    hgt = 250
    # axes
    d.rectangle([L, ys, W - R, ys + hgt], outline=(60, 60, 60), width=2)
    d.text((L, ys - 34), f"{LBL[n]}：轮速指令(蓝) / 实测轮速(黑) / 轮力矩(红)", font=font(20), fill=(20, 20, 20))
    y0 = 8.0; y1 = -8.0
    def yy(v):
        return ys + hgt - (v - y1) / (y0 - y1) * hgt
    d.line([L, yy(0), W - R, yy(0)], fill=(200, 200, 200), width=1)
    for v in [-6, -4, -2, 0, 2, 4, 6]:
        d.line([L - 7, yy(v), L, yy(v)], fill=(80, 80, 80))
        d.text((L - 52, yy(v) - 9), str(v), font=font(15), fill=(70, 70, 70))
    def xx(t):
        return L + t / tt[-1] * (W - R - L)
    d.line([(xx(t), yy(c)) for t, c in zip(tt, cmd[w])], fill=(20, 90, 220), width=3, joint="curve")
    d.line([(xx(t), yy(m)) for t, m in zip(tt, mea[w])], fill=(20, 20, 20), width=2, joint="curve")
    # torque on its own scale, right axis
    ts = np.abs(tau[w]).max() + 1e-9
    d.line([(xx(t), ys + hgt - (ttt / (2 * ts) + 0.5) * hgt * 0.9) for t, ttt in zip(tt, tau[w])],
           fill=(200, 30, 30), width=1, joint="curve")
    d.text((W - R + 8, ys + 6), f"τ±{ts:.1f}Nm", font=font(15), fill=(200, 30, 30))
    d.line([L, ys - 6, W - R, ys - 6], fill=(230, 230, 230))
d.text((L, 20), "同一段 300ms 行走数据：kd=2.0 力矩锯齿 vs kd=0.5 平滑", font=font(24), fill=(20, 20, 20))
img.save(os.path.join(OUT, "fig3_time_domain.png"))
print("fig3 ok")
