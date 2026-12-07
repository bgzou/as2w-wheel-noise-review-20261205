# -*- coding: utf-8 -*-
# A14: numeric self-check of the figure inputs (so we know the plotted ranges are sane).
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for n in ["kd2.0", "kd1.0", "kd0.5"]:
    z = np.load(os.path.join(HERE, f"align_{n}.npz"))
    f = z["f"]; P = z["P_tau"] * 4
    m = (f >= 1) & (f <= 250)
    print(f"{n}: PSD(1-250Hz) min={P[m].min():.3e} max={P[m].max():.3e} "
          f"@fmax={f[m][np.argmax(P[m])]:.1f}Hz; PSD(45-55Hz) mean={P[(f>=45)&(f<=55)].mean():.2e}")
    g = z["grid"]; cmd = z["cmd_w"][:, 0]; mea = z["mea_w"][:, 0]; tau = z["tau_w"][:, 0]
    t0 = None
    for s in range(20000, len(g) - 400, 500):
        w = slice(s, s + 300)
        if 4.0 < np.median(np.abs(mea[w])) < 9.0 and np.std(mea[w]) < 4.0:
            t0 = s; break
    if t0 is None:
        t0 = 20000
    w = slice(t0, t0 + 300)
    print(f"   fig3 window: t0={t0} mea[{np.median(mea[w]):.2f}] std={np.std(mea[w]):.2f} "
          f"max|tau|={np.abs(tau[w]).max():.2f} cmd_range=[{cmd[w].min():.2f},{cmd[w].max():.2f}] "
          f"mea_range=[{mea[w].min():.2f},{mea[w].max():.2f}]")
