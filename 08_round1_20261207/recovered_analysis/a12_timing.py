# -*- coding: utf-8 -*-
# A12: timing audit -- policy frame age (sensor staleness), LowCmd write jitter, and the
# implied dead time of the whole pipeline.
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = r"<FIELD_PROJECT>\交付包\1203_四足平地行走lowjit15b\启动脚本工程\logs\field_sessions"
SESS = [("kd2.0", "20261203-164952_lowjit15b"), ("kd0.5", "20261203-180622_lowjit15b"),
        ("kd1.0", "20261203-183041_lowjit15b")]

for name, sess in SESS:
    age = []; mono = []
    with open(os.path.join(ROOT, sess, "debug_policy.csv"), "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if len(p) < 6 or p[0] != "DEBUG_POLICY":
                continue
            mono.append(int(p[1])); age.append(float(p[4]))
    mono = np.array(mono); age = np.array(age)
    dt = np.diff(mono) / 1e6
    print(f"== {name}: policy frames={len(age)}")
    print(f"   frame interval ms: p50={np.median(dt):.3f} p99={np.percentile(dt,99):.3f} max={dt.max():.2f}")
    print(f"   sensor age at decision: p50={np.median(age)*1000:.3f} ms p95={np.percentile(age,95)*1000:.3f} "
          f"max={age.max()*1000:.2f} ms  (>5ms: {100*np.mean(age>0.005):.1f}%)")
    lc = []
    with open(os.path.join(ROOT, sess, "debug_lowcmd.csv"), "r", errors="replace") as f:
        f.readline()
        for line in f:
            p = line.split(",")
            if p and p[0] == "DEBUG_LOWCMD":
                lc.append(int(p[1]))
    lc = np.array(lc); d = np.diff(lc) / 1e6
    print(f"   LowCmd interval ms: p50={np.median(d):.3f} p95={np.percentile(d,95):.3f} p99.9={np.percentile(d,99.9):.3f} max={d.max():.2f}; "
          f"gaps>3ms: {int((d>3).sum())}, >5ms: {int((d>5).sum())}, total frames={len(lc)}")
