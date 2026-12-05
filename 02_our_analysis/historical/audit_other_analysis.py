"""只读复核另一份分析的旧日志字段、频率和分段口径。"""
import csv
import json
from pathlib import Path
import numpy as np
import pandas as pd

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[3]
BASE = ROOT / '部署测试/04_调试记录/logs/field_sessions'


def load_monitor(path):
    data = []
    with path.open(encoding='utf-8', errors='replace') as f:
        for r in csv.reader(f):
            if r[0:1] == ['LOW_SAMPLE'] and len(r) >= 224:
                # 14 个公共字段，随后每轴 q/dq/ddq/tau/mode/temp 六项。
                data.append([float(r[1]), int(r[4]),
                             *[float(r[14 + 6 * slot + j])
                               for slot in [13, 12, 15, 14] for j in [1, 3]]])
    return np.array(data)


def band_rms(x, fs, lo=80, hi=140):
    sp = np.fft.rfft(x - x.mean())
    freq = np.fft.rfftfreq(len(x), 1 / fs)
    mask = (freq >= lo) & (freq <= hi)
    # 单边非直流/奈奎斯特频点的 Parseval RMS，区别于 2/N 的幅值归一化。
    return float(np.sqrt(2 * (abs(sp[mask]) ** 2).sum()) / len(x))


summary = {'motor_offset': 14, 'logical_wheel_order_slots': [13, 12, 15, 14], 'sessions': {}}
for name in ['20261126-181220_flatstep-factory', '20261126-181023_flatstep-factory',
             '20261127-143653_v66glideland-flatstep-factory']:
    path = BASE / name
    ticks = []
    phase = 'FLATSTEP' if 'v66glideland' in name else 'WALK'
    with (path / 'debug_policy.csv').open(encoding='utf-8') as f:
        for r in csv.reader(f):
            if len(r) > 4 and r[0] == 'DEBUG_POLICY' and r[2] == phase:
                ticks.append(int(r[3]))
    ticks = np.array(ticks)
    groups = np.split(ticks, np.flatnonzero(np.diff(ticks) > 100) + 1)
    data = load_monitor(path / 'low_capture_fast.log')
    # 保留每个连续踏步区间，再在实际 elapsed_ms 上划分连续 2 秒窗。
    bands = []
    for g in groups:
        seg = data[(data[:, 1] >= g[0]) & (data[:, 1] <= g[-1])]
        for a in np.arange(seg[0, 0], seg[-1, 0] - 1999, 2000):
            w = seg[(seg[:, 0] >= a) & (seg[:, 0] < a + 2000)]
            fs = 1000 * (len(w) - 1) / (w[-1, 0] - w[0, 0])
            bands.append([band_rms(w[:, 2 + 2 * i], fs) for i in range(4)])
    bands = np.array(bands)
    selected = np.concatenate([data[(data[:, 1] >= g[0]) & (data[:, 1] <= g[-1])] for g in groups])
    summary['sessions'][name] = dict(phase=phase, samples=len(selected), two_second_windows=len(bands),
        band_80_140_rms_p99=np.quantile(bands, .99, axis=0).tolist(),
        band_80_140_rms_max=bands.max(axis=0).tolist(),
        FL_dq_peak=float(abs(selected[:, 2]).max()), FL_tau_peak=float(abs(selected[:, 3]).max()))

s = pd.read_csv(ROOT / '部署测试/04_调试记录/logs/081212_T5_rx_step_fullrate/lowstate.csv')
w = s[s.t_ms.ge(106310) & s.t_ms.lt(106710)]
fs = 1000 * (len(w) - 1) / (w.t_ms.iloc[-1] - w.t_ms.iloc[0])
x = w.dq12.to_numpy(); sp = abs(np.fft.rfft((x - x.mean()) * np.hanning(len(x))))
f = np.fft.rfftfreq(len(x), 1 / fs); band = (f >= 200) & (f <= 500)
summary['new_106_31_106_71'] = dict(samples=len(w), estimated_fs=fs,
        peak_hz=float(f[band][sp[band].argmax()]),
        same_bin_if_assume_1000hz=float((f[band][sp[band].argmax()]) * 1000 / fs))

summary['old_getup_FL_whole_session'] = {}
for name in ['20261116-184500_getup', '20261116-190443_getup']:
    d = load_monitor(BASE / name / 'low_capture_fast.log')
    summary['old_getup_FL_whole_session'][name] = dict(dq_min=float(d[:, 2].min()),
        dq_max=float(d[:, 2].max()), tau_min=float(d[:, 3].min()), tau_max=float(d[:, 3].max()))

(OUT / 'other_analysis_audit.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(summary, ensure_ascii=False, indent=2))
