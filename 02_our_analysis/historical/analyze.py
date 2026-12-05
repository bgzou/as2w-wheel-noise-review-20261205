"""只读复核新狗 roboparty 会话，并与旧狗同权重 FLATSTEP v9 证据对照。

在项目根运行：python 部署测试/04_调试记录/logs/20261130_cldog_squeal_review/analyze.py
仅在本脚本所在目录新建分析产物，不改原始会话、控制配置或源码。
"""
from pathlib import Path
import csv
import hashlib
import json
import tarfile

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[3]
NEW = ROOT / '部署测试/04_调试记录/logs/081212_T5_rx_step_fullrate'
OLD = ROOT / '部署参考/1128_策略3落地慢速/启动脚本工程/logs/field_sessions/20261128-104119_v66glideland-flatstep-factory'


def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def spectral(x, fs):
    x = np.asarray(x, dtype=float)
    # 每个连续窗口独立计算；不拼接断续振荡片段。
    x = x - x.mean()
    w = np.hanning(len(x))
    f = np.fft.rfftfreq(len(x), 1 / fs)
    p = abs(np.fft.rfft(x * w)) ** 2
    high = (f >= 100) & (f <= 500)
    frac = float(p[high].sum() / max(p[1:].sum(), 1e-30))
    rms = float(np.sqrt(2 * p[high].sum() / (len(x) * (w * w).sum())))
    peak = float(f[high][np.argmax(p[high])])
    return peak, frac, rms, f, p


def span_stats(d):
    dt = np.diff(d.t_ms.to_numpy())
    return dict(rows=len(d), first_ms=int(d.t_ms.iloc[0]), last_ms=int(d.t_ms.iloc[-1]),
                mean_hz=float(1000 * (len(d) - 1) / (d.t_ms.iloc[-1] - d.t_ms.iloc[0])),
                dt_ms_quantiles=np.quantile(dt, [0, .5, .95, .99, 1]).tolist(),
                dt_zero_count=int((dt == 0).sum()), gap_ge6ms=int((dt >= 6).sum()))


def main():
    s = pd.read_csv(NEW / 'lowstate.csv')
    c = pd.read_csv(NEW / 'lowcmd.csv')
    p = pd.read_csv(NEW / 'policy.csv')
    assert s.t_ms.is_monotonic_increasing and s.tick.is_monotonic_increasing
    summary = {'source': str(NEW.relative_to(ROOT)),
               'time_origin': 'CSV t_ms / 1000, without subtracting first lowstate t_ms',
               'new_files': {f.name: {'bytes': f.stat().st_size, 'sha256': digest(f)} for f in NEW.iterdir() if f.is_file()},
               'rates': {n: span_stats(d) for n, d in [('state', s), ('command', c), ('policy', p)]}}
    du = s.tick.diff().eq(0)
    motion_cols = [f'{a}{k}' for a in ['q', 'dq', 'tau'] for k in range(16)]
    differences = s[motion_cols].diff().abs().max(axis=1)
    summary['same_tick'] = {'count': int(du.sum()), 'with_different_measurements': int((du & differences.gt(0)).sum()),
                            'interpretation': 'Tick is millisecond quantized; retain these distinct samples.'}
    summary['fault_values'] = {a: s[a].value_counts().to_dict() for a in ['motorstate_or', 'warning_or']}
    summary['policy_wheel_q_unique_counts'] = {str(k): int(p[f'q{k}'].nunique()) for k in range(12, 16)}

    key = p[['skill', 'phase', 'sent']].astype(str).agg('/'.join, axis=1)
    phases = []
    for _, d in p.assign(key=key, group=key.ne(key.shift()).cumsum()).groupby('group'):
        a, b = d.t_ms.iloc[0] / 1000, (d.t_ms.iloc[-1] + 20) / 1000
        sw = s[s.t_ms.ge(a * 1000) & s.t_ms.lt(b * 1000)]
        cw = c[c.t_ms.ge(a * 1000) & c.t_ms.lt(b * 1000)]
        row = dict(key=d.key.iloc[0], start_s=float(a), end_s=float(b), frames=len(d))
        if len(sw):
            row.update(wheel_dq_peak=float(sw[[f'dq{k}' for k in range(12, 16)]].abs().max().max()),
                       wheel_tau_peak=float(sw[[f'tau{k}' for k in range(12, 16)]].abs().max().max()),
                       leg_dq_peak=float(sw[[f'dq{k}' for k in range(12)]].abs().max().max()),
                       leg_tau_peak=float(sw[[f'tau{k}' for k in range(12)]].abs().max().max()))
        row['wheel_kd_values'] = sorted(cw.kd12.unique().tolist())
        phases.append(row)
    summary['phases'] = phases

    # 接收时间仅到毫秒。以每个连续窗的首末实际时长估采样率，不把中位 1 ms 当严格 1 kHz。
    windows = []
    for a in np.arange(0, 170.25, .25):
        sw = s[s.t_ms.ge(a * 1000) & s.t_ms.lt((a + .25) * 1000)]
        if len(sw) < 100:
            continue
        fs = (len(sw) - 1) / ((sw.t_ms.iloc[-1] - sw.t_ms.iloc[0]) / 1000)
        cw = c[c.t_ms.ge(a * 1000) & c.t_ms.lt((a + .25) * 1000)]
        for k in range(12, 16):
            v = sw[f'dq{k}'].to_numpy()
            hz, frac, rms, _, _ = spectral(v, fs)
            windows.append(dict(start_s=float(a), axis=k, fs=fs, peak_hz=hz, high_fraction=frac, high_rms=rms,
                                dq_peak=float(abs(v).max()), tau_peak=float(sw[f'tau{k}'].abs().max()),
                                flips=float((v[1:] * v[:-1] < 0).mean()),
                                cmd_min=float(cw[f'dq{k}'].min()), cmd_max=float(cw[f'dq{k}'].max()),
                                cmd_max_gap_ms=float(cw.t_ms.diff().max())))
    win = pd.DataFrame(windows)
    # 这是分析分类阈值，不是现场安全门限。
    win['oscillation'] = (win.high_fraction > .4) & (win.high_rms > .3)
    win.to_csv(OUT / 'windows.csv', index=False)
    summary['oscillation_window_rule'] = '0.25s continuous windows, 100..500Hz energy >40% and band dq RMS >0.3 rad/s; analytic classifier only'
    summary['oscillation_by_wheel'] = {}
    for k in range(12, 16):
        w = win[win.axis.eq(k) & win.oscillation]
        summary['oscillation_by_wheel'][str(k)] = dict(windows=len(w),
                    start_s=w.start_s.tolist(), peak_hz_median=float(w.peak_hz.median()) if len(w) else None,
                    peak_hz_range=[float(w.peak_hz.min()), float(w.peak_hz.max())] if len(w) else [])

    examples = []
    for a, b in [(93, 93.25), (143, 143.25), (145.5, 145.75), (148, 148.25)]:
        sw = s[s.t_ms.ge(a * 1000) & s.t_ms.lt(b * 1000)]
        cw = c[c.t_ms.ge(a * 1000) & c.t_ms.lt(b * 1000)]
        pw = p[p.t_ms.ge(a * 1000) & p.t_ms.lt(b * 1000)]
        fs = (len(sw) - 1) / ((sw.t_ms.iloc[-1] - sw.t_ms.iloc[0]) / 1000)
        e = dict(start_s=a, end_s=b, fs=fs, sticks_abs_max=pw[['ly', 'lx', 'rx']].abs().max().to_dict())
        for col in ['q12', 'dq12', 'tau12']:
            hz, frac, rms, _, _ = spectral(sw[col].to_numpy(), fs)
            e[col] = dict(min=float(sw[col].min()), max=float(sw[col].max()), peak_hz=hz, high_fraction=frac, high_rms=rms)
        e['actual_wheel_command'] = {col: [float(cw[col].min()), float(cw[col].max())] for col in ['dq12', 'kp12', 'kd12', 'tau12']}
        examples.append(e)
    summary['examples'] = examples

    step = p[p.skill.eq('step') & p.phase.eq('Active')]
    summary['sticks'] = {}
    for col in ['ly', 'lx', 'rx']:
        active = step[col].abs().ge(.05).to_numpy()
        edges = np.diff(np.r_[False, active, False].astype(int))
        starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
        summary['sticks'][col] = dict(episodes=len(starts), occupied_seconds=float(active.sum() * .02),
                max_episode_seconds=float(max((z - a) * .02 for a, z in zip(starts, ends))),
                abs_peak=float(step[col].abs().max()))

    # 核对三份相同策略权重：新框架、旧工程现行副本、1127 成功归档的源码包。
    model_paths = [ROOT / '部署参考/cldog/src/inference/robots/as2w/models/flatstep/policy.onnx',
                   ROOT / '部署参考/cpp_deploy-as2w/models/flatstep/policy.onnx']
    summary['models'] = {str(q.relative_to(ROOT)): digest(q) for q in model_paths}
    archive = ROOT / '部署测试/08_策略归档/1127_踏步行走_起身行走_落地_四合一状态控制_归档/01_源码/cpp_deploy-as2w.tar.gz'
    with tarfile.open(archive) as tf:
        member = [m for m in tf.getmembers() if m.name.endswith('models/flatstep/policy.onnx')][0]
        summary['models']['1127_success_archive:' + member.name] = hashlib.sha256(tf.extractfile(member).read()).hexdigest()

    # 旧狗 1128 三次完整链路：用策略 tick 区间选出监测中同一踏步状态，避免混入起身/落地。
    old_pol = []
    with (OLD / 'debug_policy.csv').open(encoding='utf-8') as fh:
        for r in csv.reader(fh):
            if len(r) > 60 and r[0] == 'DEBUG_POLICY' and r[2] == 'FLATSTEP':
                nobs = int(r[57]); state_index = 58 + nobs; nstate = int(r[state_index])
                raw_index = state_index + 1 + nstate
                applied_index = raw_index + 32 + 64
                assert len(r) >= applied_index + 64
                old_pol.append([int(r[1]), int(r[3]), *map(float, r[5:8]),
                                *[float(r[applied_index + k * 4 + 1]) for k in range(12, 16)]])
    op = pd.DataFrame(old_pol, columns=['mono_ns', 'tick', 'vx', 'vy', 'wz', 'cmdFL', 'cmdFR', 'cmdRL', 'cmdRR'])
    groups = op.tick.diff().gt(100).cumsum()
    ranges = [(int(g.tick.min()), int(g.tick.max())) for _, g in op.groupby(groups)]
    captured = []
    with (OLD / 'low_capture_fast.log').open(encoding='utf-8', errors='replace') as fh:
        for r in csv.reader(fh):
            if len(r) < 224 or r[0] != 'LOW_SAMPLE':
                continue
            tick = int(r[4])
            if any(a <= tick <= b for a, b in ranges):
                captured.append([tick, *[float(r[14 + slot * 6 + j]) for j in [0, 1, 3] for slot in [13, 12, 15, 14]]])
    os = pd.DataFrame(captured, columns=['tick', *[f'{a}{k}' for a in ['q', 'dq', 'tau'] for k in range(12, 16)]])
    summary['old_v9_session'] = dict(source=str(OLD.relative_to(ROOT)), policy_frames=len(op), tick_intervals=ranges,
            monitor_samples=len(os), monitoring_nominal_hz=500,
            wheel_dq_peaks=os[[f'dq{k}' for k in range(12, 16)]].abs().max().to_dict(),
            wheel_tau_peaks=os[[f'tau{k}' for k in range(12, 16)]].abs().max().to_dict(),
            command_peaks=op[['cmdFL', 'cmdFR', 'cmdRL', 'cmdRR']].abs().max().to_dict(),
            command_axes_peaks=op[['vx', 'vy', 'wz']].abs().max().to_dict())
    summary['new_step_wheels'] = {}
    ns = s[s.t_ms.ge(51072) & s.t_ms.lt(158852)]
    nc = c[c.t_ms.ge(51072) & c.t_ms.lt(158852)]
    for k in range(12, 16):
        summary['new_step_wheels'][str(k)] = dict(dq_peak=float(ns[f'dq{k}'].abs().max()),
            tau_peak=float(ns[f'tau{k}'].abs().max()), command_peak=float(nc[f'dq{k}'].abs().max()),
            command_step_peak=float(nc[f'dq{k}'].diff().abs().max()))
    summary['old_v9_session']['command_step_peaks'] = op.groupby(groups)[['cmdFL', 'cmdFR', 'cmdRL', 'cmdRR']].diff().abs().max().to_dict()
    os.to_csv(OUT / 'old_v9_step_monitor.csv', index=False)

    # 新链路发送间隔和振荡的关联：仅对踏步段计算，结果只能说明关联。
    w = win[win.axis.eq(12) & win.start_s.ge(51.25) & win.start_s.lt(158.75)]
    summary['timing_association'] = {str(k): dict(windows=len(g),
        windows_with_gap_ge6ms=int(g.cmd_max_gap_ms.ge(6).sum()), max_gap_ms=float(g.cmd_max_gap_ms.max()))
        for k, g in w.groupby('oscillation')}

    # 两张静态科学图，直接对应原始日志。
    plt.rcParams.update({'font.size': 10})
    fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True, constrained_layout=True)
    st = s.t_ms.to_numpy() / 1000
    for k, lab in zip(range(12, 16), ['FL (DDS13)', 'FR (DDS12)', 'RL (DDS15)', 'RR (DDS14)']):
        # 全程用各窗峰值，避免画图抽样漏掉 400Hz 纹波。
        w = win[win.axis.eq(k)]
        ax[0].plot(w.start_s, w.dq_peak, label=lab, lw=1)
        ax[1].plot(w.start_s, w.tau_peak, label=lab, lw=1)
    w = win[win.axis.eq(12)]
    ax[2].plot(w.start_s, w.high_rms, color='tab:blue', label='FL dq RMS, 100-500 Hz')
    ax[0].set_ylabel('max |dq| per 0.25 s [rad/s]'); ax[1].set_ylabel('max |tau_est| [Nm]')
    ax[2].set_ylabel('band RMS [rad/s]'); ax[2].set_xlabel('session t_ms / 1000 [s]')
    for a in ax:
        a.axvspan(51.052, 158.852, color='gray', alpha=.1)
        a.grid(alpha=.25); a.legend(loc='upper left', ncol=4)
    ax[0].set_title('New AS2-W / roboparty: wheel oscillation is concentrated on FL')
    fig.savefig(OUT / 'new_session_overview.png', dpi=160); plt.close(fig)

    sw = s[s.t_ms.ge(143000) & s.t_ms.lt(143250)]
    cw = c[c.t_ms.ge(143000) & c.t_ms.lt(143250)]
    fig, ax = plt.subplots(3, 1, figsize=(12, 9), constrained_layout=True)
    a, b = 143.10, 143.13
    t = sw.t_ms.to_numpy() / 1000
    ax[0].plot(t, sw.dq12, '.-', ms=2, label='measured FL dq (~1053 Hz)')
    ax[0].step(cw.t_ms / 1000, cw.dq12, where='post', lw=2, label='issued dq12 (500 Hz)')
    ax[0].set_xlim(a, b); ax[0].set_ylabel('rad/s'); ax[0].legend()
    ax[1].plot(t, sw.tau12, '.-', ms=2, label='FL tau_est')
    ax[1].set_xlim(a, b); ax[1].set_ylabel('Nm'); ax[1].legend()
    fs = (len(sw) - 1) / ((sw.t_ms.iloc[-1] - sw.t_ms.iloc[0]) / 1000)
    for col, lab in [('dq12', 'FL'), ('dq13', 'FR'), ('dq14', 'RL'), ('dq15', 'RR')]:
        _, _, _, f, pw = spectral(sw[col].to_numpy(), fs)
        ax[2].semilogy(f, pw / max(pw[1:].sum(), 1e-30), label=lab)
    ax[2].set_xlim(0, 500); ax[2].set_ylim(1e-8, 1); ax[2].set_ylabel('normalized FFT power'); ax[2].set_xlabel('Hz')
    ax[2].legend(ncol=4)
    for a in ax: a.grid(alpha=.25)
    fig.suptitle('143.00-143.25 s: nonzero issued velocity, FL response near 420 Hz')
    fig.savefig(OUT / 'fl_command_vs_oscillation.png', dpi=160); plt.close(fig)

    (OUT / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({k: summary[k] for k in ['rates', 'same_tick', 'models', 'old_v9_session', 'timing_association']}, ensure_ascii=False, indent=2))
    print('Oscillation windows:', {k: {a: b for a, b in v.items() if a != 'start_s'} for k, v in summary['oscillation_by_wheel'].items()})


if __name__ == '__main__':
    main()
