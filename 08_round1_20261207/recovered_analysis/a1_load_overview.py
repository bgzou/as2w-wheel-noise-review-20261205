# -*- coding: utf-8 -*-
"""A1: 负载三个会话的高频 LOW_SAMPLE / DEBUG_LOWCMD / DEBUG_POLICY，输出基本时间轴与速率统计。"""
import os, sys, json
import numpy as np

ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
SESSIONS = {
    "kd2.0": "20261203-164952_lowjit15b",
    "kd0.5": "20261203-180622_lowjit15b",
    "kd1.0": "20261203-183041_lowjit15b",
}
NM = 35

def load_low(path):
    rows = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 7 + 6 * NM:
                continue
            rows.append(p)
    n = len(rows)
    elapsed = np.empty(n); tick = np.empty(n, dtype=np.int64)
    quat = np.empty((n, 4)); gyro = np.empty((n, 3))
    q = np.empty((n, NM)); dq = np.empty((n, NM)); ddq = np.empty((n, NM)); tau = np.empty((n, NM))
    for i, p in enumerate(rows):
        elapsed[i] = float(p[1]); tick[i] = int(p[4])
        quat[i] = [float(x) for x in p[7:11]]
        gyro[i] = [float(x) for x in p[11:14]]
        base = 14
        for m in range(NM):
            o = base + 6 * m
            q[i, m] = float(p[o]); dq[i, m] = float(p[o + 1])
            ddq[i, m] = float(p[o + 2]); tau[i, m] = float(p[o + 3])
    return dict(elapsed=elapsed, tick=tick, quat=quat, gyro=gyro, q=q, dq=dq, ddq=ddq, tau=tau)

def load_lowcmd(path):
    mono = []; tick = []; dq = []; kd = []; q = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_LOWCMD" or len(p) < 5 + 7 * 16:
                continue
            mono.append(int(p[1])); tick.append(int(p[2]))
            row_q = np.empty(16); row_dq = np.empty(16); row_kd = np.empty(16)
            for a in range(16):
                o = 5 + 7 * a
                # slot,mode,q,dq,kp,kd,tau
                row_q[a] = float(p[o + 2]); row_dq[a] = float(p[o + 3]); row_kd[a] = float(p[o + 5])
            q.append(row_q); dq.append(row_dq); kd.append(row_kd)
    return dict(mono=np.array(mono, dtype=np.int64), tick=np.array(tick, dtype=np.int64),
                q=np.array(q), dq=np.array(dq), kd=np.array(kd))

def load_policy(path):
    mono = []; ph = []; tick = []; cmd = []; raw = []
    with open(path, "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if not p or p[0] != "DEBUG_POLICY" or len(p) < 12:
                continue
            mono.append(int(p[1])); ph.append(p[2]); tick.append(int(p[3]))
            cmd.append([float(p[5]), float(p[6]), float(p[7])])
    return dict(mono=np.array(mono, dtype=np.int64), phase=ph, tick=np.array(tick), cmd=np.array(cmd))

out = {}
for name, sess in SESSIONS.items():
    b = os.path.join(ROOT, sess)
    lo = load_low(os.path.join(b, "low_capture_fast.log"))
    el = lo["elapsed"]
    dt = np.diff(el)
    print(f"== {name} ({sess})")
    print(f"   low samples={len(el)} duration={el[-1]/1000:.2f}s  dt(ms) median={np.median(dt):.2f} "
          f"p95={np.percentile(dt,95):.2f} max={dt.max():.2f}")
    dtk = np.diff(lo["tick"])
    print(f"   tick step median={np.median(dtk):.0f} min={dtk.min()} max={dtk.max()} "
          f"tick rate={len(el)/((el[-1]-el[0])/1000):.1f} Hz")
    lc = load_lowcmd(os.path.join(b, "debug_lowcmd.csv"))
    mdt = np.diff(lc["mono"]) / 1e6
    print(f"   lowcmd rows={len(mdt)} rate={len(mdt)/((lc['mono'][-1]-lc['mono'][0])/1e9):.1f} Hz "
          f"dt(ms) median={np.median(mdt):.3f} p95={np.percentile(mdt,95):.3f} max={mdt.max():.2f} min={mdt.min():.3f}")
    print(f"   lowcmd kd wheels = {lc['kd'][:, 12:16].mean(axis=0).round(3)}  legs kd = {lc['kd'][:, 0:12].mean(axis=0).round(3)}")
    print(f"   lowcmd state len ok; rows={lc['q'].shape}")
    pol = load_policy(os.path.join(b, "debug_policy.csv"))
    pm = np.diff(pol["mono"]) / 1e6
    print(f"   policy rows={len(pm)} rate={len(pm)/((pol['mono'][-1]-pol['mono'][0])/1e9):.1f} Hz "
          f"dt(ms) median={np.median(pm):.3f} p95={np.percentile(pm,95):.3f}")
    cmdn = np.linalg.norm(pol["cmd"], axis=1)
    for thr in (0.05, 0.2):
        idx = np.where(cmdn > thr)[0]
        print(f"   policy |cmd|>{thr}: {len(idx)} rows ({100*len(idx)/len(cmdn):.0f}%)")
    np.savez_compressed(os.path.join(os.path.dirname(__file__), f"cache_{name}.npz"),
                        el=lo["elapsed"], tick=lo["tick"], quat=lo["quat"], gyro=lo["gyro"],
                        q=lo["q"], dq=lo["dq"], ddq=lo["ddq"], tau=lo["tau"],
                        lc_mono=lc["mono"], lc_tick=lc["tick"], lc_q=lc["q"], lc_dq=lc["dq"], lc_kd=lc["kd"],
                        pol_mono=pol["mono"], pol_tick=pol["tick"], pol_cmd=pol["cmd"])
print("saved caches")
