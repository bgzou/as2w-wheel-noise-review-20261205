"""诊断记录的同机 monotonic 时间匹配；不是端到端控制延迟测量。"""
from pathlib import Path
import json,os
import numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
SRC=Path(os.environ.get('AS2W_AUDIT_CACHE',str(ROOT/'部署测试/04_调试记录/logs/20261207_lowjit15b_supplement/colleague_analysis')))
RAW=Path(os.environ.get('AS2W_AUDIT_RAW',str(ROOT/'部署测试/04_调试记录/logs/logs平地行走异响/logs/field_sessions')))
rows=[]
for n,s in [('kd2.0','20261203-164952_lowjit15b'),('kd0.5','20261203-180622_lowjit15b'),('kd1.0','20261203-183041_lowjit15b')]:
    z=np.load(SRC/f'cache_{n}.npz',allow_pickle=False)
    mono=z['lc_mono']; targets=np.stack([z['lc_q'],z['lc_dq']],axis=-1)
    dt=[];ages=[];total=0;previous=None;unchanged=0
    with (RAW/s/'debug_policy.csv').open(errors='replace') as h:
        for line in h:
            p=line.strip().split(',')
            if len(p)<200 or p[0]!='DEBUG_POLICY' or p[2]!='WALK':continue
            a=np.array(p[-64:],dtype=float).reshape(16,4)[:,:2]
            total+=1;ages.append(float(p[4])*1000)
            if previous is not None and np.max(abs(a-previous))<1e-6:
                unchanged+=1;continue
            previous=a
            t=int(p[1]);lo=np.searchsorted(mono,t-5_000_000);hi=np.searchsorted(mono,t+20_000_000)
            match=np.flatnonzero(np.max(abs(targets[lo:hi]-a),axis=(1,2))<1e-6)
            if len(match):dt.append((int(mono[lo+match[0]])-t)/1e6)
    rows.append({'session':s,'walk_policy_records':total,'unchanged_targets_skipped':unchanged,
                 'matched_new_targets':len(dt), 'first_matching_lowcmd_record_minus_policy_record_ms':
                 {'min':float(np.min(dt)),'p50':float(np.median(dt)),'p95':float(np.percentile(dt,95)),
                  'p99':float(np.percentile(dt,99)),'max':float(np.max(dt))},
                 'logged_sensor_age_ms':{'p50':float(np.median(ages)),'p95':float(np.percentile(ages,95))}})
out={'method':'DEBUG_POLICY最后64字段applied(q,dq,kp,kd)x16，取q/dq，与同序LowCmd全部16轴q/dq匹配，绝对容差1e-6；搜policy记录前5ms至后20ms。',
     'limitations':['记录时间位置须以实际运行版本源码确认；不是传感器采样至电机执行的总时延。',
     '允许负差以揭示线程日志时间先后，不将负差解释成物理负延迟。',
     '已排除连续重复目标，但非唯一轨迹标识；不得拿互相关/响应峰时差充当纯传输时延。'], 'sessions':rows}
(HERE/'policy_write_timing.json').write_text(json.dumps(out,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(out,ensure_ascii=False,indent=2))
