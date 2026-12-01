"""Audit full-rate recordings and compare algorithms without inventing ground truth."""

import argparse
import csv
import json
from pathlib import Path
import numpy as np

from .comparison import NAMES, LABELS
from .eskf import rotation
from .protocol import Parser


def analyze(directory, output=None, windows=()):
    directory=Path(directory); output=Path(output) if output else directory/"analysis"
    output.mkdir(parents=True,exist_ok=True)
    stamps=[];times=[];cost=[];lag=[];acc=[];gyro=[];phase=[];ready_times=[]
    rpy={n:[] for n in NAMES};bias={n:[] for n in NAMES};up={n:[] for n in NAMES}
    markers=[];summary=None;faults=[];current="unmarked";clock_resets=0
    # Read a stable prefix if the GUI is still recording; tolerate its final
    # incomplete line, but never silently ignore malformed complete lines.
    with (directory/"samples.jsonl").open(encoding="utf-8") as f:
        while line:=f.readline():
            if not line.endswith("\n"):break
            d=json.loads(line)
            if d['type']=='marker':markers.append(d);current=d['phase']
            if d['type']=='summary':summary=d
            if d['type']!='sample':continue
            clock_resets=max(clock_resets,d.get('time_resets',0))
            stamps.append(d['device_time_ms']);times.append(d['elapsed_s'])
            cost.append(d.get('processing_us',0));lag.append(d.get('receive_lag_relative_ms',0))
            acc.append(d['acc_m_s2']);gyro.append(d['gyro_deg_s'])
            alg=d.get('algorithms',{})
            if not d['ready']:continue
            if any('quat_wxyz' not in alg.get(n,{}) for n in NAMES):
                faults.append(dict(time=d['elapsed_s'],algorithms=alg));continue
            ready_times.append(d['elapsed_s'])
            phase.append(current if not clock_resets else f"{current}/clock_epoch_{d.get('time_resets',0)}")
            for n in NAMES:
                rpy[n].append(alg[n]['rpy_deg']);bias[n].append(np.degrees(alg[n]['bias_rad_s']))
                up[n].append(rotation(alg[n]['quat_wxyz']).T@np.array([0.,0.,1.]))
    if not stamps:raise RuntimeError("No sample records")
    times=np.asarray(times);ready_times=np.asarray(ready_times);phase=np.asarray(phase)
    for n in NAMES:
        rpy[n]=np.asarray(rpy[n]);bias[n]=np.asarray(bias[n]);up[n]=np.asarray(up[n])
    delta=(np.diff(np.asarray(stamps,dtype=np.int64)))&0xffffffff
    unique,counts=np.unique(delta,return_counts=True)
    raw_parser=Parser();raw_stamps=[]
    # Capture size once to bound this audit while live acquisition continues.
    remaining=(directory/"serial.bin").stat().st_size
    with (directory/"serial.bin").open('rb') as f:
        while remaining:
            b=f.read(min(65536,remaining));remaining-=len(b)
            if not b:break
            raw_stamps.extend(s.device_time_ms for s in raw_parser.feed(b))
    with (directory/"samples.csv").open() as f:
        csv_count=sum(1 for _ in csv.DictReader(f))
    discontinuities=int(np.sum((delta>100)|(delta==0)))
    audit=dict(recording=str(directory.resolve()),closed_recording=summary is not None,
               samples=len(stamps),sensor_duration_s=float(times[-1]-times[0]),
               measured_rate_hz=(len(stamps)-1)/(times[-1]-times[0]) if times[-1]>times[0] and not discontinuities else None,
               time_discontinuities=discontinuities,
               intervals_ms={str(u):int(c) for u,c in zip(unique,counts)},
               raw_stats=raw_parser.stats,raw_samples=len(raw_stamps),csv_samples=csv_count,
               raw_json_timestamps_exact=raw_stamps==stamps,
               live_prefix_timestamps_match=raw_stamps[:min(len(stamps),len(raw_stamps))]==stamps[:min(len(stamps),len(raw_stamps))],
               processing_mean_us=float(np.mean(cost)),processing_p99_us=float(np.percentile(cost,99)),
               processing_max_us=float(np.max(cost)),relative_lag_max_ms=float(np.max(lag)),
               relative_lag_last_ms=float(lag[-1]),
               gyro_abs_max_deg_s=np.max(np.abs(gyro),axis=0).tolist(),
               summary=summary,markers=markers,algorithm_fault_count=len(faults),
               external_orientation_ground_truth=False,phases={},analysis_windows=list(windows))
    selections=[(str(label),phase==label) for label in dict.fromkeys(phase)]
    selections += [(label,(ready_times>=lo)&(ready_times<hi)) for label,lo,hi in windows]
    for label,mask in selections:
        tt=ready_times[mask];metrics={}
        if not len(tt):continue
        for n in NAMES:
            angles=rpy[n][mask];bb=bias[n][mask];heading=np.degrees(np.unwrap(np.radians(angles[:,2])))
            metrics[n]=dict(roll_pitch_mean_deg=angles[:,:2].mean(0).tolist(),
                            roll_pitch_std_deg=angles[:,:2].std(0).tolist(),
                            yaw_change_deg=float(heading[-1]-heading[0]),
                            yaw_slope_deg_min=float(np.polyfit(tt-tt[0],heading,1)[0]*60) if len(tt)>1 else None,
                            gyro_bias_change_deg_s=(bb[-1]-bb[0]).tolist(),
                            gyro_bias_final_deg_s=bb[-1].tolist())
        disagreements={}
        for i,a in enumerate(NAMES):
            for b in NAMES[i+1:]:
                distance=np.degrees(np.arccos(np.clip(np.sum(up[a][mask]*up[b][mask],axis=1),-1,1)))
                disagreements[a+"_vs_"+b]=dict(mean_deg=float(distance.mean()),max_deg=float(distance.max()))
        audit['phases'][str(label)]=dict(samples=int(mask.sum()),start_s=float(tt[0]),end_s=float(tt[-1]),
                                       metrics=metrics,tilt_disagreement=disagreements)
    (output/"analysis.json").write_text(json.dumps(audit,ensure_ascii=False,indent=2))
    if len(ready_times):plot(output,times,np.array(acc),np.array(gyro),ready_times,rpy,bias,markers)
    return audit


def plot(output,t,acc,gyro,tt,rpy,bias,markers):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    colors=("#087fbc","#d68500","#8e58bc")
    fig,axs=plt.subplots(3,2,figsize=(14,10),constrained_layout=True)
    stride=max(1,len(t)//6000);st=max(1,len(tt)//6000)
    for j in range(3):
        axs[0,0].plot(t[::stride],acc[::stride,j],label='XYZ'[j],lw=.8)
        axs[0,1].plot(t[::stride],gyro[::stride,j],label='XYZ'[j],lw=.8)
    axs[0,0].set(title='Raw specific force (includes gravity)',ylabel='m/s²')
    axs[0,1].set(title='Raw angular velocity',ylabel='deg/s')
    for j,ax in enumerate((axs[1,0],axs[1,1],axs[2,0])):
        for name,label,color in zip(NAMES,LABELS,colors):
            y=rpy[name][:,j]
            if j==2:y=np.degrees(np.unwrap(np.radians(y)))
            ax.plot(tt[::st],y[::st],label=label,color=color,lw=1.)
        ax.set(title=('Roll / about Y','Pitch / about X','Relative yaw (unwrapped)')[j],ylabel='deg')
    for name,label,color in zip(NAMES,LABELS,colors):
        axs[2,1].plot(tt[::st],np.linalg.norm(bias[name][::st],axis=1),label=label,color=color)
    axs[2,1].set(title='Estimated gyro bias magnitude',ylabel='deg/s')
    for ax in axs.flat:
        ax.grid(alpha=.2);ax.legend(fontsize=8);ax.set_xlabel('Sensor time (s)')
        for m in markers:ax.axvline(m['elapsed_s'],color='gray',lw=.7,ls='--')
    fig.suptitle('N300 Pro / 500 Hz | no external attitude truth | plots decimated, metrics full rate')
    fig.savefig(output/'real_comparison.png',dpi=150);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('recording');p.add_argument('--output')
    p.add_argument('--window',action='append',default=[],help='Explicit analysis slice label:start_s:end_s; not a recorded action marker')
    a=p.parse_args();windows=[]
    for value in a.window:
        label,lo,hi=value.split(':');windows.append((label,float(lo),float(hi)))
    r=analyze(a.recording,a.output,windows)
    print(json.dumps({k:v for k,v in r.items() if k not in ('phases','summary','markers')},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
