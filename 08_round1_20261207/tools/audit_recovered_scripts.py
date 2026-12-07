"""只读复核恢复的缓存/脚本；不导入或执行同事脚本的顶层写操作。"""
from pathlib import Path
import ast, json, csv, hashlib, os
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SRC = Path(os.environ.get('AS2W_AUDIT_CACHE', str(ROOT / '部署测试/04_调试记录/logs/20261207_lowjit15b_supplement/colleague_analysis')))
RAW = Path(os.environ.get('AS2W_AUDIT_RAW', str(ROOT / '部署测试/04_调试记录/logs/logs平地行走异响/logs/field_sessions')))

tree = ast.parse((SRC/'a25_figs_v2.py').read_text(encoding='utf-8'))
safe = ast.Module(body=[n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ['spec','band','read_cmd']], type_ignores=[])
ns = {'np': np}
exec(compile(safe, 'a25_functions_only', 'exec'), ns)

def proper(x, fs=500., nper=1024):
    chunks=np.lib.stride_tricks.sliding_window_view(x,nper)[::nper//2].copy()
    t=np.arange(nper,dtype=float);t-=t.mean()
    chunks-=chunks.mean(axis=1,keepdims=True)
    chunks-=((chunks@t)/(t@t))[:,None]*t
    w=np.hanning(nper)
    p=np.mean(abs(np.fft.rfft(chunks*w,axis=1))**2,axis=0)/(fs*np.sum(w*w))
    p[1:-1]*=2
    return np.fft.rfftfreq(nper,1/fs),p

def band(f, p):
    m=(f>=80)&(f<200)
    return float(np.sqrt(np.trapezoid(p[m], f[m])))

# 已知 RMS=1 的窄带信号；比较独立向量化密度实现并核验 Parseval。
t=np.arange(8192)/500
x=np.sqrt(2)*np.sin(2*np.pi*125*t)
f,p=ns['spec'](x); f2,p2=proper(x)
synthetic={'time_rms':float(np.std(x)), 'old_band_rms':band(f,p),
           'density_band_rms':band(f2,p2), 'ratio':band(f,p)/band(f2,p2),
           'expected_ratio_sqrt_fs_over_2':float(np.sqrt(500/2))}
rows=[]; checks=[]
for name,sess,kd in [('kd2.0','20261203-164952_lowjit15b',2.),
                     ('kd1.0','20261203-183041_lowjit15b',1.),
                     ('kd0.5','20261203-180622_lowjit15b',.5)]:
    with np.load(SRC/f'cache_{name}.npz',allow_pickle=False) as z:
        tick=z['tick']; tau=z['tau'][:,12:16]; dq=z['dq'][:,12:16]
        el=z['el']; q=z['q']
        # 从源日志均匀抽取 21 行验证 tick/q/dq/tau，而非把缓存当独立证据。
        picks=set(np.linspace(0,len(tick)-1,21,dtype=int)); i=0; ok=0
        with (RAW/sess/'low_capture_fast.log').open(errors='replace') as h:
            for line in h:
                p=line.strip().split(',')
                if len(p)<14+35*6 or p[0]!='LOW_SAMPLE':continue
                if i in picks:
                    assert int(p[4])==tick[i]
                    for slot in range(12,16):
                        o=14+6*slot
                        assert float(p[o])==q[i,slot]
                        assert float(p[o+1])==dq[i,slot-12]
                        assert float(p[o+3])==tau[i,slot-12]
                    ok+=1
                i+=1
        assert i==len(tick)
        checks.append({'session':sess,'raw_rows':i,'matched_sample_rows':ok,
                       'tick_step_median_ms':float(np.median(np.diff(tick))),
                       'elapsed_step_median_ms':float(np.median(np.diff(el))),
                       'elapsed_step_max_ms':float(np.max(np.diff(el)))})
        tk,cmdc=ns['read_cmd'](RAW/sess/'debug_lowcmd.csv')
        moving=np.flatnonzero(np.max(np.abs(dq),axis=1)>3.)
        runs=[r for r in np.split(moving,np.where(np.diff(moving)>1)[0]+1) if len(r)>=1024]
        old=[]; corrected=[]; model_old=[]; model_corrected=[]
        for run in runs:
            s=slice(run[0],run[-1]+1)
            j=np.clip(np.searchsorted(tk,tick[s],side='right')-1,0,len(tk)-1)
            for ch in range(4):
                c=cmdc[j,12+ch]; y=np.empty_like(c); y[0]=c[0]
                a=1-np.exp(-.002/(.010/kd))
                for k in range(1,len(c)):y[k]=y[k-1]+a*(c[k]-y[k-1])
                m=kd*(c-y)
                f,p=ns['spec'](tau[s,ch]); old.append(band(f,p))
                f,p=proper(tau[s,ch]); corrected.append(band(f,p))
                f,p=ns['spec'](m); model_old.append(band(f,p))
                f,p=proper(m); model_corrected.append(band(f,p))
        rows.append({'session':sess,'kd':kd,'continuous_runs':len(runs),
                     'axis_run_pairs':len(old),'old_mean_band_rms_Nm':float(np.mean(old)),
                     'corrected_mean_band_rms_Nm':float(np.mean(corrected)),
                     'old_model_mean_band_rms_Nm':float(np.mean(model_old)),
                     'corrected_model_mean_band_rms_Nm':float(np.mean(model_corrected)),
                     'squared_ratio_of_means_pct':float(100*np.mean(model_corrected)**2/np.mean(corrected)**2)})
    with np.load(SRC/f'align_{name}.npz',allow_pickle=False) as z:
        print(name,'align keys',z.files)
        for key in ['t','tt','grid','tick']:
            if key in z and z[key].ndim==1:
                checks[-1]['align_grid_key']=key
                checks[-1]['align_grid_step']=float(np.median(np.diff(z[key])))
                break

result={'synthetic':synthetic,'cache_checks':checks,'a25_exact_selection':rows,
        'limitations':['按同事连续移动片段与逐轮/片段均值原样复算，非全会话RMS。',
        '500Hz名义采样，保留原有不均匀采样局限。',
        '假设J=.010的模型仅复现同事算法；不验证固件、纯时延或剩余能量来源。',
        '模型/实测共同缩放，比例不因PSD归一化修正而改变；均值平方比不是严格累计能量比。']}
(HERE/'audit_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
with (HERE/'corrected_band_metrics.csv').open('w',newline='',encoding='utf-8-sig') as h:
    w=csv.DictWriter(h,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
print(json.dumps(result,ensure_ascii=False,indent=2))
