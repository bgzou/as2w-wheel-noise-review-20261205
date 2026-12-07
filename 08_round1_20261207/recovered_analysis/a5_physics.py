# -*- coding: utf-8 -*-
"""A5: 关键物理量 —— 轮系等效惯量 J（tau/ddq 回归）、速度环时间常数、指令->力矩时延、
    力矩换向率、高频能量、行走姿态角、负载下垂（速度跟踪误差）。"""
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SESS = [("kd2.0", "20261203-164952_lowjit15b", 2.0), ("kd0.5", "20261203-180622_lowjit15b", 0.5),
        ("kd1.0", "20261203-183041_lowjit15b", 1.0)]


def load_lowcmd(path):
    mono = []; tick = []; state = []
    dq = []; kd = []; tau = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            mono.append(int(p[1])); tick.append(int(p[2])); state.append(p[3])
            rdq = np.zeros(16); rkd = np.zeros(16); rtau = np.zeros(16)
            for a in range(16):
                o = 5 + 7 * a
                s = int(p[o])
                rdq[s] = float(p[o + 3]); rkd[s] = float(p[o + 5]); rtau[s] = float(p[o + 6])
            dq.append(rdq); kd.append(rkd); tau.append(rtau)
    return (np.array(mono, dtype=np.int64), np.array(tick, dtype=np.int64), np.array(state),
            np.array(dq), np.array(kd), np.array(tau))


def euler(quat):
    w, x, y, z = quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
print("=== 1) 轮系等效惯量 J：tau_est vs ddq 回归（轮在空中的段，|tau|>0.3 且 未被地面顶住）")
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    tau = d["tau"][:, 12:16]; ddq = d["ddq"][:, 12:16]; dq = d["dq"][:, 12:16]
    Js = []
    for ch in range(4):
        m = (np.abs(tau[:, ch]) > 0.3) & (np.abs(ddq[:, ch]) > 20)
        if m.sum() < 50:
            continue
        A = np.column_stack([ddq[m, ch], np.ones(m.sum())])
        coef, *_ = np.linalg.lstsq(A, tau[m, ch], rcond=None)
        Js.append(coef[0])
    print(f"  {name}: J_eff per wheel [kg m^2] = {np.round(Js,4)}  -> median {np.median(Js):.4f}")

print("\n=== 2) 速度跟踪（下垂误差）与力矩统计：只用 |dk_cmd|>3 rad/s 的样本")
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    lc_mono, lc_tick, lc_state, lc_dq, lc_kd, lc_tau = load_lowcmd(os.path.join(ROOT, sess, "debug_lowcmd.csv"))
    tk0 = max(lc_tick[0], d["tick"][0]); tk1 = min(lc_tick[-1], d["tick"][-1])
    grid = np.arange(tk0, tk1, 1)
    def itp(tt, vv):
        o = np.argsort(tt); return np.interp(grid, tt[o], vv[o])
    cmd = np.column_stack([itp(lc_tick, lc_dq[:, w]) for w in range(12, 16)])
    mea = np.column_stack([itp(d["tick"], d["dq"][:, w]) for w in range(12, 16)])
    tau = np.column_stack([itp(d["tick"], d["tau"][:, w]) for w in range(12, 16)])
    kv = np.column_stack([itp(lc_tick, lc_kd[:, w]) for w in range(12, 16)])
    m = (np.abs(cmd) > 3.0) & (np.abs(kv - kd) < 1e-3)
    e = (cmd - mea)
    print(f"  {name}: n={m.sum()}  cmd|.|={np.abs(cmd[m]).mean():5.2f}  mea|.|={np.abs(mea[m]).mean():5.2f} "
          f"rel_err={np.mean(np.abs(e[m])/np.maximum(np.abs(cmd[m]),1e-6)):.3f} "
          f"tau_rms={np.sqrt((tau[m]**2).mean()):.2f}N_m  tau|p99|={np.percentile(np.abs(tau[m]),99):.2f}")

print("\n=== 3) 力矩换向率与力矩变化率（行走段，全部四轮）")
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    tau = d["tau"][:, 12:16]; dq = d["dq"][:, 12:16]
    dur = d["el"][-1] / 1000.0
    sgn = np.sign(tau)
    for ch in range(4):
        rev = np.sum(np.abs(np.diff(sgn[:, ch])) > 0) / dur
    rev = np.mean([np.sum(np.abs(np.diff(sgn[:, ch])) > 0) / dur for ch in range(4)])
    hf = tau - np.apply_along_axis(lambda x: np.convolve(x, np.ones(25) / 25, mode="same"), 0, tau)
    print(f"  {name}: torque sign reversals = {rev:6.1f} /s   |d tau|/sample={np.abs(np.diff(tau,axis=0)).mean():.4f} N_m"
          f"   HF(|f>~40Hz|) rms = {hf[30:-30].std(axis=0).round(3)}")

print("\n=== 4) 行走姿态：纯 vx 指令时段的 roll/pitch 均值与轮速")
for name, sess, kd in SESS:
    d = np.load(os.path.join(HERE, f"cache_{name}.npz"))
    roll, pitch, yaw = euler(d["quat"])
    cmd = d["pol_cmd"]
    t_pol = (d["pol_mono"] - d["pol_mono"][0]) / 1e9
    t_cap = d["el"] / 1000.0 - d["el"][0] / 1000.0
    fwd = (cmd[:, 0] > 0.3) & (np.abs(cmd[:, 1]) < 0.05) & (np.abs(cmd[:, 2]) < 0.05)
    bwd = (cmd[:, 0] < -0.3) & (np.abs(cmd[:, 1]) < 0.05) & (np.abs(cmd[:, 2]) < 0.05)
    for lab, m in (("vx>+0.3", fwd), ("vx<-0.3", bwd)):
        if m.sum() < 20:
            print(f"  {name} {lab}: too few ({m.sum()})"); continue
        t0, t1 = t_pol[m][0], t_pol[m][-1]
        mc = (t_cap >= t0) & (t_cap <= t1)
        print(f"  {name} {lab}: n={m.sum():4d} t={t0:5.1f}-{t1:5.1f}s  "
              f"roll={roll[mc].mean():6.2f}deg pitch={pitch[mc].mean():6.2f}deg "
              f"yaw_rate={np.degrees(d['gyro'][mc,2]).mean():6.2f}deg/s "
              f"pitch_std={pitch[mc].std():5.2f}")
