from pathlib import Path
import csv,json
import numpy as np
ROOT=Path(__file__).resolve().parent
DATA=ROOT/'reassembled/03_field_logs/lowjit15b'
def write(rel,text):
 p=ROOT/'recomputed'/rel;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text,encoding='utf-8')
summaries=[]
for session in sorted((DATA/'field_sessions').iterdir()):
    if not (session/'debug_policy.csv').exists():continue
    pol=[]
    with (session/'debug_policy.csv').open(encoding='utf-8',errors='replace') as ff:
        for r in csv.reader(ff):
            if r[:1]==['DEBUG_POLICY'] and len(r)>58 and r[2]=='WALK':pol.append((int(r[3]),[float(x) for x in r[5:8]]))
    if not pol:continue
    tk=np.array([x[0] for x in pol]);groups=np.split(tk,np.flatnonzero(np.diff(tk)>100)+1);ranges=[(g[0],g[-1]) for g in groups]
    cmd=[];gain=set()
    with (session/'debug_lowcmd.csv').open(encoding='utf-8',errors='replace') as ff:
        for r in csv.reader(ff):
            if r[:1]!=['DEBUG_LOWCMD'] or len(r)<117:continue
            if any(a<=int(r[2])<=b for a,b in ranges):
                gain.add(tuple(float(r[5+7*i+j]) for i in [0,12] for j in [4,5]))
                cmd.append((r[1],r[2],*[r[5+7*i+3] for i in range(12,16)]))
    samples=[]
    with (session/'low_capture_fast.log').open(encoding='utf-8',errors='replace') as ff:
        for r in csv.reader(ff):
            if r[:1]!=['LOW_SAMPLE'] or len(r)<224:continue
            if any(a<=int(r[4])<=b for a,b in ranges):samples.append([float(r[1]),int(r[4]),*[float(r[14+6*s+j]) for s in [13,12,15,14] for j in [0,1,3]]])
    arr=np.array(samples); bands=[]
    for a,b in ranges:
        seg=arr[(arr[:,1]>=a)&(arr[:,1]<=b)]
        for start in np.arange(seg[0,0],seg[-1,0]-999,1000):
            w=seg[(seg[:,0]>=start)&(seg[:,0]<start+1000)]
            fs=1000*(len(w)-1)/(w[-1,0]-w[0,0]);freq=np.fft.rfftfreq(len(w),1/fs);h=np.hanning(len(w));vals=[]
            for i in range(4):
                x=w[:,2+3*i+2];sp=abs(np.fft.rfft((x-x.mean())*h))**2
                vals.append(float(np.sqrt(2*sp[(freq>=80)&(freq<=200)].sum()/(len(x)*(h*h).sum()))))
            bands.append(vals)
    row=dict(session=session.name,policy_walk_frames=len(pol),selected_state_samples=len(arr),
        gains_leg_kp_kd_wheel_kp_kd=sorted(gain),wheel_order=['FL_DDS13','FR_DDS12','RL_DDS15','RR_DDS14'],
        wheel_dq_abs_peaks=[float(abs(arr[:,3+3*i]).max()) for i in range(4)],
        wheel_tau_abs_peaks=[float(abs(arr[:,4+3*i]).max()) for i in range(4)],
        tau_80_200Hz_1s_window_rms_median=np.median(bands,axis=0).tolist(),
        tau_80_200Hz_1s_window_rms_p95=np.quantile(bands,.95,axis=0).tolist(),windows=len(bands),
        commanded_axes_abs_peaks=np.max(np.abs([x[1] for x in pol]),axis=0).tolist())
    summaries.append(row)
    # 浏览友好节选：从实际WALK段取首尾及四等分位置，不用结果挑选片段。
    src=(session/'low_capture_fast.log').read_text(encoding='utf-8',errors='replace').splitlines()
    lines=[ln for ln in src if ln.startswith('LOW_SAMPLE,') and len(ln.split(','))>=224]
    excerpts=[src[0]]
    for start in sorted(set([0,len(lines)//4,len(lines)//2,3*len(lines)//4,max(0,len(lines)-120)])):
        excerpts.extend(lines[start:start+120])
    write('02_our_analysis/excerpts/'+session.name+'_state.txt','\n'.join(excerpts)+'\n')
    write('02_our_analysis/excerpts/'+session.name+'_commands.csv','mono_ns,lowstate_tick,FL_dq,FR_dq,RL_dq,RR_dq\n'+'\n'.join(','.join(x) for x in cmd[::10])+'\n')
write('02_our_analysis/session_metrics.json',json.dumps(summaries,indent=2))
