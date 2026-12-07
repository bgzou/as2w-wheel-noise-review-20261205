# -*- coding: utf-8 -*-
# 图4（概念图）：什么叫"台阶"、什么叫"被整形成斜坡"。
# 用一阶环模型仿真：同一条 20 ms 阶梯指令，喂给 τ=5ms(kd=2.0) 和 τ=20ms(kd=0.5) 两种环。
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
        _fc[sz] = ImageFont.truetype(FONT, sz) if os.path.exists(FONT) else ImageFont.load_default()
    return _fc[sz]


T_STEP = 0.020          # 指令每 20 ms 变一次
DELTA = 0.15            # 每次台阶的大小 rad/s
N_STEP = 8
dt = 0.0002
T = np.arange(0, N_STEP * T_STEP, dt)
# 阶梯指令（ZOH）
cmd = 5.0 + DELTA * np.floor(T / T_STEP + 1e-9)

def loop(tau):
    a = 1 - np.exp(-dt / tau)
    y = np.empty_like(cmd)
    y[0] = cmd[0]
    for k in range(1, len(cmd)):
        y[k] = y[k - 1] + a * (cmd[k] - y[k - 1])
    return y


y2 = loop(0.005)   # kd=2.0, J=0.01 -> tau=5ms
y5 = loop(0.020)   # kd=0.5, tau=20ms
t2 = 2.0 * (cmd - y2)
t5 = 0.5 * (cmd - y5)
print("kd=2.0 力矩尖峰最大 %.3f Nm；kd=0.5 最大 %.3f Nm" % (t2.max(), t5.max()))
print("kd=2.0 每 20ms 末残差 %.3f rad/s；kd=0.5 残差 %.3f rad/s"
      % (cmd[::int(T_STEP / dt) - 1][:N_STEP][-1] - y2[::int(T_STEP / dt) - 1][:N_STEP][-1],
         cmd[::int(T_STEP / dt) - 1][:N_STEP][-1] - y5[::int(T_STEP / dt) - 1][:N_STEP][-1]))

W, H = 1120, 980
L, R = 120, 60
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)
RED, GRN, GRAY, BLU = (200, 30, 30), (10, 140, 60), (150, 150, 150), (20, 90, 200)
tmax = T[-1]


def xx(t):
    return L + t / tmax * (W - R - L)


def panel(y0, h, lo, hi, title, ylab):
    d.rectangle([L, y0, W - R, y0 + h], outline=(60, 60, 60), width=1)
    d.text((L, y0 - 30), title, font=font(20), fill=(20, 20, 20))
    for v in np.linspace(lo, hi, 5):
        y = y0 + h - (v - lo) / (hi - lo) * h
        d.line([L, y, W - R, y], fill=(240, 240, 240), width=1)
        d.line([L - 6, y, L, y], fill=(90, 90, 90))
        d.text((L - 62, y - 8), f"{v:.2f}", font=font(14), fill=(70, 70, 70))
    d.text((6, y0 + 6), ylab, font=font(15), fill=(40, 40, 40))
    return lambda v: y0 + h - (v - lo) / (hi - lo) * h


# —— 面板1：目标（阶梯）——
y1 = panel(90, 200, 4.85, 6.3, "① 目标轮速：每 20 ms 才变一次 → 这就是“台阶”", "")
for k in range(N_STEP):
    v = 5.0 + DELTA * k
    x0, x1 = xx(k * T_STEP), xx((k + 1) * T_STEP)
    d.line([(x0, y1(v)), (x1, y1(v))], fill=BLU, width=4)
    if k:
        d.line([(x0, y1(v - DELTA)), (x0, y1(v))], fill=BLU, width=4)
# 标注
d.text((xx(0.021), y1(5.16) - 16), "“台阶” = 一次跳变", font=font(16), fill=(20, 60, 160))
a0, a1 = xx(0.0), xx(T_STEP)
d.line([(a0 + 6, y1(4.95)), (a1 - 6, y1(4.95))], fill=(90, 90, 90), width=1)
d.text((a0 + 8, y1(4.95) + 4), "平台：整整 20 ms 一动不动", font=font(15), fill=(90, 90, 90))

# —— 面板2：实际轮速 ——
y2f = panel(370, 200, 4.85, 6.3, "② 实际轮速：同一串台阶，两种“脚力”跟出来的结果不同", "")
for k in range(N_STEP):
    v = 5.0 + DELTA * k
    x0, x1 = xx(k * T_STEP), xx((k + 1) * T_STEP)
    d.line([(x0, y2f(v)), (x1, y2f(v))], fill=(215, 215, 215), width=2)
d.line([(xx(t), y2f(v)) for t, v in zip(T[::3], y2[::3])], fill=RED, width=3)
d.line([(xx(t), y2f(v)) for t, v in zip(T[::3], y5[::3])], fill=GRN, width=3)
d.text((xx(0.055), y2f(5.62)), "kd=2.0（τ=5 ms）：5 ms 就跟到 → 速度“贴着台阶走”", font=font(17), fill=RED)
d.text((xx(0.055), y2f(5.06)), "kd=0.5（τ=20 ms）：20 ms 才跟到 → 台阶被“拉成斜坡”", font=font(17), fill=GRN)

# —— 面板3：力矩 ——
y3 = panel(650, 200, -0.05, 0.35, "③ 由“目标 − 实际”直接乘 kd 得到的力矩：台阶越高越尖", "")
d.line([(xx(0), y3(0)), (xx(tmax), y3(0))], fill=(200, 200, 200), width=1)
d.line([(xx(t), y3(v)) for t, v in zip(T[::3], t5[::3])], fill=GRN, width=3)
d.line([(xx(t), y3(v)) for t, v in zip(T[::3], t2[::3])], fill=RED, width=2)
d.text((xx(0.045), y3(0.27)), "kd=2.0：每 20 ms 一根 0.29 Nm 尖峰（尖锐、5 ms 就衰减）", font=font(17), fill=RED)
d.text((xx(0.045), y3(0.045)), "kd=0.5：约 0.12 Nm，但宽而缓 —— 是“鼓包”不是“尖峰”", font=font(17), fill=GRN)

d.text((L, 22), "图4（概念图）“台阶”与“斜坡”是什么", font=font(24), fill=(20, 20, 20))
d.text((L, 54), "同一串 20 ms 阶梯指令；台阶 Δ=0.15 rad/s；环时间常数 τ=J/kd", font=font(16), fill=(80, 80, 80))
d.text((L, 900), "注：这条通道只占 kd=2.0 时 2% 的可听能量（§10.1）；本图只解释“台阶/斜坡”两个词的物理含义。",
       font=font(16), fill=(120, 120, 120))
d.text((L, 925), "实际系统里台阶的上升沿被驱动侧平滑过（§10.9），真实尖峰比红色更圆、更小。",
       font=font(16), fill=(120, 120, 120))
img.save(os.path.join(HERE, "fig4_staircase_vs_ramp.png"))
print("fig4 saved")
